/**
 * @file CanExternal.cpp
 * @author Oscar (oscarckh0818@gmail.com),
 *         Chiho (nganchihon@gmail.com),
 *         Planeson (carson.cpk@proton.me)
 * @brief Implementation for the CanExternal class for handling external CAN communication.
 * @version 0.2
 * @date 2026-11-10
 * 
 * @copyright Copyright (c) 2026 Red Bird Racing
 * 
 */

#include "CanExternal.hpp"

CanExternal::CanExternal(MCP2515 &can_external_, AmsState &ams_state_, Ams &ams_)
    : can_external(can_external_), ams_state(ams_state_), ams(ams_)
{
}

void CanExternal::waitHost()
{
    can_frame read_frame;

    uint32_t start_time = millis();

    while (!(can_external.readMessage(&read_frame) == MCP2515::ERROR_OK && read_frame.can_id == CAN_EXTERNAL_DETERMINE_HOST_ADDRESS))
    {
        if (millis() - start_time > DEBUG_INTERVAL)
        {
            ams_state.sdc_active = digitalRead(PIN_SDC) == SDC_CLOSED;
            sendDebug(); // Send debug information to the host (VCU or CHARGER)
        }
    }
    // Process the response from the slave
    // For example, you can check the data in read_frame.data to determine if the host is VCU or CHARGER
    ams_state.host_vcu = (read_frame.data[0]);     // Expected: 0x01 for VCU, 0x00 for CHARGER
}

void CanExternal::readBalanceAllow()
{
    can_frame read_frame;
    while (can_external.readMessage(&read_frame) == MCP2515::ERROR_OK)
    {
        if (read_frame.can_id == CAN_EXTERNAL_BALANCE_ALLOW_ADDRESS)
        {
            ams_state.balance_allowed = true;
            ams_state.balance_allow_timestamp = millis();
        }
    }

    if (millis() - ams_state.balance_allow_timestamp > CAN_BALANCE_ALLOW_TIMEOUT)
    {
        ams_state.balance_allowed = false;
    }
}

void CanExternal::sendVCUBDUCUData()
{
    // Create a CAN frame to send the host data to the slaves
    if (ams_state.fault_flags)
    {
        // If SDC fault is active, send a panic message to the slaves
        can_frame send_panic_frame = {
            CAN_EXTERNAL_PANIC_ADDRESS, // CAN ID for the panic message
            1,                          // Data length code (DLC)
            ams_state.fault_flags             // Panic data (can be customized as needed)
        };

        can_external.sendMessage(&send_panic_frame); // Send the CAN frame to the slave
    }

    uint8_t ams_state_byte = ams_state.fault_flags << 2; // Ignore I2C and CAN Timeout
    ams_state_byte |= static_cast<uint8_t>(ams_state.air_state) & 0x03; // Combine fault flags and AIR state into a single byte
    
    can_frame send_vcu_frame = {
        CAN_EXTERNAL_VCU_BDUCU_ADDRESS, // CAN ID for the VCU data
        4,                        // Data length code (DLC)
        ams_state_byte,                     // Placeholder data (can be customized as needed)
        ams.scaleMaxMinVoltageToVCU(ams_state.voltage_min), // Scaled minimum voltage
        ams.scaleMaxMinTemperatureToVCU(ams_state.temperature_max), // Scaled maximum temperature
        // imbalance_index (max voltage - min voltage)
    };

    can_external.sendMessage(&send_vcu_frame); // Send the CAN frame to the slave
}

void CanExternal::sendVCUAMSData()
{
    // Create a CAN frame to send the host data to the slaves
    if (ams_state.fault_flags)
    {
        // If SDC fault is active, send a panic message to the slaves
        can_frame send_panic_frame = {
            CAN_EXTERNAL_PANIC_ADDRESS, // CAN ID for the panic message
            1,                          // Data length code (DLC)
            ams_state.fault_flags             // Panic data (can be customized as needed)
        };

        can_external.sendMessage(&send_panic_frame); // Send the CAN frame to the slave
    }

    uint8_t ams_state_byte = ams_state.fault_flags << 2; // Ignore I2C and CAN Timeout
    ams_state_byte |= static_cast<uint8_t>(ams_state.air_state) & 0x03; // Combine fault flags and AIR state into a single byte
    
    can_frame send_vcu_frame = {
        CAN_EXTERNAL_VCU_AMS_DATA_ADDRESS, // CAN ID for the VCU data
        8,                        // Data length code (DLC)
        ams_state_byte,                     // Placeholder data (can be customized as needed)
        ams.scaleSOCToVCU(ams_state.battery_soc), // Scaled SOC
        ams.scaleACTSVoltageToVCU(ams_state.raw_ac_voltage), // Scaled AC voltage
        ams.scaleACTSVoltageToVCU(ams_state.raw_tc_voltage), // Scaled TC voltage
        // static_cast<uint8_t>(ams.scaleHallSensorToVCU(ams_state.coulomb_count)), // Scaled Hall sensor value
        ams.scaleMaxMinVoltageToVCU(ams_state.voltage_max), // Scaled maximum voltage
        ams.scaleMaxMinVoltageToVCU(ams_state.voltage_min), // Scaled minimum voltage
        ams.scaleMaxMinTemperatureToVCU(ams_state.temperature_max), // Scaled maximum temperature
        ams.scaleMaxMinTemperatureToVCU(ams_state.temperature_min)  // Scaled minimum temperature
    };

    can_external.sendMessage(&send_vcu_frame); // Send the CAN frame to the slave
}

void CanExternal::sendChargerOverallData()
{
    // Create a CAN frame to send the host data to the slaves
    if (ams_state.fault_flags)
    {
        // If SDC fault is active, send a panic message to the slaves
        can_frame send_panic_frame = {
            CAN_EXTERNAL_PANIC_ADDRESS, // CAN ID for the panic message
            1,                          // Data length code (DLC)
            ams_state.fault_flags             // Panic data (can be customized as needed)
        };

        can_external.sendMessage(&send_panic_frame); // Send the CAN frame to the slave
    }

    can_frame send_battery_frame = {
        CAN_EXTERNAL_CHARGER_BATTERY_OVERALL_ADDRESS, // CAN ID for the battery status
        5,                              // Data length code (DLC)
        ams_state.battery_soc,                // Battery SOC
        static_cast<uint8_t>(ams_state.voltage_min & 0xFF),          // Minimum voltage (low byte)
        static_cast<uint8_t>((ams_state.voltage_min >> 8) & 0xFF),   // Minimum voltage (high byte)
        static_cast<uint8_t>(ams_state.voltage_max & 0xFF),          // Maximum voltage (low byte)
        static_cast<uint8_t>((ams_state.voltage_max >> 8) & 0xFF)   // Maximum voltage (high byte)
    };

    can_external.sendMessage(&send_battery_frame); // Send the CAN frame to the slave

    can_frame send_temperature_frame = {
        CAN_EXTERNAL_CHARGER_TEMPERATURE_OVERALL_ADDRESS, // CAN ID for the temperature status
        4,                              // Data length code (DLC)
        static_cast<uint8_t>(ams_state.temperature_min & 0xFF),      // Minimum temperature (low byte)
        static_cast<uint8_t>((ams_state.temperature_min >> 8) & 0xFF), // Minimum temperature (high byte)
        static_cast<uint8_t>(ams_state.temperature_max & 0xFF),      // Maximum temperature (low byte)
        static_cast<uint8_t>((ams_state.temperature_max >> 8) & 0xFF) // Maximum temperature (high byte)
    };

    can_external.sendMessage(&send_temperature_frame); // Send the CAN frame to the slave
}

void CanExternal::sendChargerIndividualData(uint8_t slave_index)
{
    if (slave_index >= NUM_SLAVE)
    {
        return;
    }

    can_frame send_battery_stat_0_frame = {
        CAN_EXTERNAL_CHARGER_BATTERY_STAT_0_BASE_ADDRESS + slave_index, // CAN ID for the battery status
        8,                              // Data length code (DLC)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][0] & 0xFF),          // Cell 0 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][0] >> 8) & 0xFF),   // Cell 0 voltage (high byte)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][1] & 0xFF),          // Cell 1 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][1] >> 8) & 0xFF),   // Cell 1 voltage (high byte)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][2] & 0xFF),          // Cell 2 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][2] >> 8) & 0xFF),   // Cell 2 voltage (high byte)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][3] & 0xFF),          // Cell 3 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][3] >> 8) & 0xFF)   // Cell 3 voltage (high byte)
    };

    can_external.sendMessage(&send_battery_stat_0_frame); // Send the CAN frame to the slave

    can_frame send_battery_stat_1_frame = {
        CAN_EXTERNAL_CHARGER_BATTERY_STAT_1_BASE_ADDRESS + slave_index, // CAN ID for the battery status
        8,                              // Data length code (DLC)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][4] & 0xFF),          // Cell 4 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][4] >> 8) & 0xFF),   // Cell 4 voltage (high byte)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][5] & 0xFF),          // Cell 5 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][5] >> 8) & 0xFF),   // Cell 5 voltage (high byte)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][6] & 0xFF),          // Cell 6 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][6] >> 8) & 0xFF),   // Cell 6 voltage (high byte)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][7] & 0xFF),          // Cell 7 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][7] >> 8) & 0xFF)   // Cell 7 voltage (high byte)
    };

    can_external.sendMessage(&send_battery_stat_1_frame); // Send the CAN frame to the slave

    can_frame send_battery_stat_2_frame = {
        CAN_EXTERNAL_CHARGER_BATTERY_STAT_2_BASE_ADDRESS + slave_index, // CAN ID for the battery status
        8,                              // Data length code (DLC)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][8] & 0xFF),          // Cell 8 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][8] >> 8) & 0xFF),   // Cell 8 voltage (high byte)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][9] & 0xFF),          // Cell 9 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][9] >> 8) & 0xFF),   // Cell 9 voltage (high byte)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][10] & 0xFF),          // Cell 10 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][10] >> 8) & 0xFF),   // Cell 10 voltage (high byte)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][11] & 0xFF),          // Cell 11 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][11] >> 8) & 0xFF)   // Cell 11 voltage (high byte)
    };

    can_external.sendMessage(&send_battery_stat_2_frame); // Send the CAN frame to the slave

    can_frame send_battery_stat_3_frame = {
        CAN_EXTERNAL_CHARGER_BATTERY_STAT_3_BASE_ADDRESS + slave_index, // CAN ID for the battery status
        4,                              // Data length code (DLC)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][12] & 0xFF),          // Cell 12 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][12] >> 8) & 0xFF),   // Cell 12 voltage(high byte)
        static_cast<uint8_t>(ams_state.cell_voltages[slave_index][13] & 0xFF),          // Cell 13 voltage (low byte)
        static_cast<uint8_t>((ams_state.cell_voltages[slave_index][13] >> 8) & 0xFF)    // Cell 13 voltage (high byte)
    };

    can_external.sendMessage(&send_battery_stat_3_frame); // Send the CAN frame to the slave

    can_frame send_temperature_stat_0_frame = {
        CAN_EXTERNAL_CHARGER_TEMPERATURE_STAT_1_BASE_ADDRESS + slave_index, // CAN ID for the temperature status
        8,                              // Data length code (DLC)
        static_cast<uint8_t>(ams_state.ntc_temperatures[slave_index][0] & 0xFF),          // NTC 0 temperature (low byte)
        static_cast<uint8_t>((ams_state.ntc_temperatures[slave_index][0] >> 8) & 0xFF),   // NTC 0 temperature (high byte)
        static_cast<uint8_t>(ams_state.ntc_temperatures[slave_index][1] & 0xFF),          // NTC 1 temperature (low byte)
        static_cast<uint8_t>((ams_state.ntc_temperatures[slave_index][1] >> 8) & 0xFF),   // NTC 1 temperature (high byte)
        static_cast<uint8_t>(ams_state.ntc_temperatures[slave_index][2] & 0xFF),          // NTC 2 temperature (low byte)
        static_cast<uint8_t>((ams_state.ntc_temperatures[slave_index][2] >> 8) & 0xFF),   // NTC 2 temperature (high byte)
        static_cast<uint8_t>(ams_state.ntc_temperatures[slave_index][3] & 0xFF),          // NTC 3 temperature (low byte)
        static_cast<uint8_t>((ams_state.ntc_temperatures[slave_index][3] >> 8) & 0xFF)    // NTC 3 temperature (high byte)
    };

    can_external.sendMessage(&send_temperature_stat_0_frame); // Send the CAN frame to the slave

    can_frame send_temperature_stat_1_frame = {
        CAN_EXTERNAL_CHARGER_TEMPERATURE_STAT_2_BASE_ADDRESS + slave_index, // CAN ID for the temperature status
        2,                              // Data length code (DLC)
        static_cast<uint8_t>(ams_state.ntc_temperatures[slave_index][4] & 0xFF),          // NTC 4 temperature (low byte)
        static_cast<uint8_t>((ams_state.ntc_temperatures[slave_index][4] >> 8) & 0xFF)    // NTC 4 temperature (high byte)
    };

    can_external.sendMessage(&send_temperature_stat_1_frame); // Send the CAN frame to the slave
}

void CanExternal::sendWaitingTsAct()
{
    can_frame send_waiting_frame = {
        CAN_EXTERNAL_WAITING_TS_ACT_ADDRESS, 
        1,                                   // Data length code (DLC)
        0x67                                 // placeholder
    };
    can_external.sendMessage(&send_waiting_frame);
}

void CanExternal::sendState()
{
    can_frame send_state_frame = {
        CAN_EXTERNAL_STATE_ADDRESS,             
        1,                                      // Data length code (DLC)
        static_cast<uint8_t>(ams_state.air_state)     // AIR
    };
    can_external.sendMessage(&send_state_frame);
}

void CanExternal::sendDebug()
{
    can_frame send_debug_frame = {
        CAN_EXTERNAL_DEBUG_ADDRESS,                 // CAN ID
        7,                                          // Data length code (DLC)
        static_cast<uint8_t>(ams_state.raw_ac_voltage & 0xFF),
        static_cast<uint8_t>((ams_state.raw_ac_voltage >> 8) & 0xFF),
        static_cast<uint8_t>(ams_state.raw_tc_voltage & 0xFF),
        static_cast<uint8_t>((ams_state.raw_tc_voltage >> 8) & 0xFF),
        ams_state.fault_flags,
        static_cast<uint8_t>(digitalRead(PIN_SDC) == SDC_CLOSED),
        static_cast<uint8_t>(ams_state.air_state)
    };
    can_external.sendMessage(&send_debug_frame);
}
