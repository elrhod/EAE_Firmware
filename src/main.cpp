///////////////////////////////////////
// File   : main.cpp
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : 

// inputs (Sensors.h)
// tempSensor = (simulated/emulated) (All temperatures are in deg C)
// startSwitch = on/off ignition
// levelSwitch

// outputs (Actuators.h)
// ouput = pump (on/off, no PWM control needed?)
// (Apendix B) pump datasheet provides other info but that is not the case for now.

// goal: Inverter and DC-DC can operate at max power without derating
// obs.: from the pump : At 95°C fluid temperature the pump controller 
//      is operating near the 130°C electronics temperature threshold.
//      PUMP_MAX 95
//      PUMP_MIN -40

#include <iostream>
#include <iomanip>
#include <chrono>
#include <thread>
#include "controller.h" 
#include <CLI/CLI.hpp>

// Simulation parameters
#define SIMULATION_DURATION_S   280      // Total simulation duration (seconds)
#define SIMULATION_DT_S         1       // Control loop time step (seconds)

struct SimulationScenario {
    int         t_start;        // Scenario becomes active at this time (seconds)
    float       heat_load_w;    // Heat emulating inverter+dc-dc
    bool        ignition_on;    // ignition switch position (on = true)
    bool        level_ok;       // Water level switch (Ok = true)
    const char* description;    // Description of the scenario
};

// array with scenarios – ordered by t_start
static const SimulationScenario scenario[] = {
    //  t_start  heat_load_w   ignition_on    level_ok  description
    {      0,      0.0f,       false,         true,     "Cold start: system off, ambient temperature"           },
    {      5,    400.0f,       true,          true,     "Ignition ON: nominal cruise load 400W"                  },
    {     30,    800.0f,       true,          true,     "Load increase: acceleration 800W"                      },
    {     80,    2000.0f,      true,          true,     "Peak load: sustained 2000W to trigger over-temp fault"  },
    {    130,      0.0f,       false,         true,     "Ignition OFF: cool-down after over-temp fault"         },
    {    170,    400.0f,       true,          true,     "Restart after over-temp cleared: nominal load"         },
    {    190,    400.0f,       false,         true,     "Ignition OFF: clean shutdown"                          },
    {    200,    400.0f,       true,          true,     "Ignition ON again: nominal load"                       },
    {    220,    400.0f,       true,          false,    "Level fault: simulated water leak"                   },
    {    230,      0.0f,       false,         true,     "Ignition OFF: level restored after leak"               },
    {    245,    400.0f,       true,          true,     "Restart after level fault cleared"                     },
    {    270,      0.0f,       false,         true,     "Final shutdown"                                        },
};

// Return the current scenario step for the simulation time
static const SimulationScenario& activeStep(int t_s) {
    static int prev_scenario = 0;
    static const int num_of_steps = sizeof(scenario) / sizeof(scenario[0]);
    const SimulationScenario* active = &scenario[0];

    for (int i = 1; i < num_of_steps; ++i) {
        if (t_s >= scenario[i].t_start) 
        {
            active = &scenario[i];
            // Only print current scenario description once
            if (prev_scenario < i)
            {
                prev_scenario = i;
                std::cout << "============================================================\n\n"
                << "Current Scenario is: " << active->description << "\n";            
                break;
            }
        }
    } 

    return *active;
}

static void printStatus(int t_s, const SensorInputs& sensors, const ActuatorOutputs& outputs, Controller& controller) 
{
    std::cout << std::fixed << std::setprecision(1)
    << "t=" << std::setw(3) << t_s << "s"
    << "  State="    << std::setw(7) << std::left << stateLabel(controller.state())  << std::right
    << "  Temp="     << std::setw(6) << sensors.temp_c << "C"
    << "  Ign="      << std::setw(4) << (sensors.ignition_on ? "ON " : "OFF")
    << "  Pump="     << std::setw(4) << (outputs.pump_on ? "ON " : "OFF")
    << "  Fan="      << std::setw(3) << static_cast<int>(outputs.fan_percentage) << "%"
    << "  Level="    << std::setw(4) << (sensors.level_ok ? "OK " : "LOW")
    << "  System is: " << (controller.hasFault(sensors) ? "FAULTY" : "Clear of faults")
    << "\n";
}

float systemModel(float current_temp, float heat_load_w, uint8_t fan_percentage, bool pump_on, float dt)
{
    const float thermal_mass = 2000.0f;  // 0.5kg water × 4000 J/kg·°C
    const float base_conductance = 0.10f;   // W/°C passive
    const float fan_conductance = 0.03f;   // W/°C per % fan duty
    float heat_dissipated;
    float net_power;

    float fan_cooling = fan_conductance * fan_percentage * (current_temp - AMBIENT_TEMP_C);
    float passive_cooling = base_conductance * (current_temp - AMBIENT_TEMP_C);
    
    if (!pump_on)
    {
        passive_cooling *= 0.30f;  // reduced transfer without flow
    }    
    heat_dissipated = fan_cooling + passive_cooling;
    net_power = heat_load_w - heat_dissipated;
  
    std::cout << std::fixed << std::setprecision(1)
    << "heat_dissipated=" << heat_dissipated << " net_power=" << net_power 
    << " new_temp=" << current_temp + net_power * dt / thermal_mass << "\n";
  
    return current_temp + net_power * dt / thermal_mass;
}

struct ProgramArgs {
    float setpoint;
    float kp;
    float ki;
    float kd;
};

ProgramArgs parseArgs(int argc, char* argv[])
{
    ProgramArgs args;
    
    CLI::App app{"Cooling Loop Simulation"};

    app.add_option("--setpoint", args.setpoint, "Temperature setpoint (C)") ->default_val(SETPOINT_C);
    app.add_option("--kp",       args.kp,       "PID proportional gain")    ->default_val(2.0f);
    app.add_option("--ki",       args.ki,       "PID integral gain")        ->default_val(0.1f);
    app.add_option("--kd",       args.kd,       "PID derivative gain")      ->default_val(0.5f);

    if (argc == 1)
    {
        std::cout << "\nNo arguments provided, using default values:\n"
            << "  --setpoint : " << args.setpoint << " C\n"
            << "  --kp : " << args.kp << "\n"
            << "  --ki : " << args.ki << "\n"
            << "  --kd : " << args.kd << "\n"
            << "\n use --help for available options.\n\n";
    }

    try {
        app.parse(argc, argv);
    }
    catch (const CLI::CallForHelp& e) {
        app.exit(e);    // prints help
        exit(0);        // stops the program
    }
    catch (const CLI::ParseError& e) {
        app.exit(e);    // prints error message
        exit(1);        // stops the program with error code
    }

    return args;
}

int main(int argc, char* argv[])
{
    // Parse user arguments
    ProgramArgs args = parseArgs(argc, argv);

    // Set controller
    Controller controller(args.kp, args.ki, args.kd);
    controller.setSetpoint(args.setpoint);

    SensorInputs sensors;
    
    std::cout << "===== INITIATING TEMPERATURE CONTROL SYSTEM SIMULATION ====\n";
    sensors.temp_c = AMBIENT_TEMP_C; // start with ambient temperature
    for (int t = 0; t <= SIMULATION_DURATION_S; t += 1)
    {
        // Update emulated sensor inputs from the scenario script
        const SimulationScenario& step = activeStep(t);

        sensors.ignition_on = step.ignition_on;
        sensors.level_ok = step.level_ok;
        sensors.temp_c = systemModel( sensors.temp_c, step.heat_load_w, controller.outputs().fan_percentage, controller.outputs().pump_on, SIMULATION_DT_S);
 
        // Run the controller
        controller.updateState(sensors);
        controller.updateOutputs(sensors);

        // Print one line of telemetry per cycle
        printStatus(t, sensors, controller.outputs(), controller);

        // Small sleep so the output is readable in a terminal
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

    }
    return 0;
}