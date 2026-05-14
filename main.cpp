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

// Simulation parameters
// #define SIMULATION_DURATION_S   80      // Total simulation duration (seconds)
#define SIMULATION_DT_S         1       // Control loop time step (seconds)

struct SimulationScenario {
    int         t_start;        // Scenario becomes active at this time (seconds)
    float       temp_load;      // Simulated temperature
    bool        ignition_on;    // ignition switch position (on = true)
    bool        level_ok;       // Coolant level switch (Ok = true)
    const char* description;    // Description of the scenario
};

// array with scenarios – ordered by t_start
static const SimulationScenario scenario[] = {
    //  t_start  temp_load   ignition_on    level_ok  description
    {       0,     10.0f,      false,      true,       "system starts off, starting temp, level sensor is good"},
    {       1,     10.0f,      true,       true,       "Ignition changed to ON, lvl good"},
    {       2,     50.0f,      false,      true,       "Ingition back to OFF, lvl good"},
    {       3,     55.0f,      true,       true,       "Ignition ON. Temp is up to simulate load incresing, lvl good"},
    {       4,     75.0f,      true,       true,       "Ignition ON. Temp is up to simulate load incresing, lvl good"},
    {       5,     90.0f,      true,       true,       "Ignition ON. Temp is up to simulate load incresing, lvl good"},
    {       6,     100.0f,     true,       true,       "Ignition ON. Temp is up to simulate temperature failure, lvl good"},
    {       7,     90.0f,      false,      true,       "Ignition ON. Temp going down to simulate load decreasing, lvl good"},
    {       8,     60.0f,      true,       true,       "Ignition ON. Temp going down to simulate load decreasing, lvl good"},
    {       9,     30.0f,      true,       true,       "Ignition ON. Temp going down to simulate load decreasing, lvl good"},
    {       10,    10.0f,      true,       false,      "Ignition ON, LVL is LOW to simulate low fluid level, lvl LOW!"},
    {       11,    50.0f,      true,       true,       "Restart after fault cleared, lvl good"},
    {       12,    10.0f,      false,      true,       "Final shutdown, lvl good"},
};

// Return the current scenario step for the simulation time
static const SimulationScenario& activeStep(int t_s) {
    static const int num_of_steps = sizeof(scenario) / sizeof(scenario[0]);

    const SimulationScenario* active = &scenario[0];
    for (int i = 1; i < num_of_steps; ++i) {
        if (t_s >= scenario[i].t_start) 
            active = &scenario[i];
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

int main()
{
    Controller controller;
    SensorInputs sensors;
    static const int num_of_steps = sizeof(scenario) / sizeof(scenario[0]);
    std::cout << "===== INITIATING TEMPERATURA CONTROL SYSTEM SIMULATION ====\n";
    for (int t = 0; t <= num_of_steps; t += 1)
    {
        // Update emulated sensor inputs from the scenario script
        const SimulationScenario& step = activeStep(t);

        sensors.ignition_on = step.ignition_on;
        sensors.level_ok = step.level_ok;
        sensors.temp_c = step.temp_load;
        std::cout << "============================================================\n\n"
                  << "Current Scenario is: " << step.description << "\n";
        // Run the controller
        controller.updateState(sensors);
        controller.updateOutputs(sensors);
        // TODO: put both in a runController method

        // // Advance the thermal model using the controller's actuator outputs
        // sensors.temperature_c = simulateTemperature(
        //     sensors.temperature_c,
        //     ambient_c,
        //     step.heat_load_w,
        //     controller.outputs().fan_percent,
        //     controller.outputs().pump_on,
        //     dt_s
        // );

        // Print one line of telemetry per cycle
        printStatus(t, sensors, controller.outputs(), controller);

        // Small sleep so the output is readable in a terminal
        std::this_thread::sleep_for(std::chrono::milliseconds(40));

    }
    return 0;
}