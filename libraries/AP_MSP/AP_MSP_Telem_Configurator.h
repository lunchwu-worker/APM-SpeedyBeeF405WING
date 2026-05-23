/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.

   MSP BetaFlight-compatible configurator backend for SpeedyBee/BF apps.
   Protocol: SerialProtocol_MSP_BFCompat (50)
*/
#pragma once

#include "AP_MSP_Telem_Backend.h"

#if HAL_MSP_ENABLED

class AP_MSP_Telem_Configurator : public AP_MSP_Telem_Backend
{
    using AP_MSP_Telem_Backend::AP_MSP_Telem_Backend;
public:
    bool is_scheduler_enabled() const override { return false; }
    AP_SerialManager::SerialProtocol get_serial_protocol() const override {
        return AP_SerialManager::SerialProtocol::SerialProtocol_MSP_BFCompat;
    }

protected:
    MSP::MSPCommandResult msp_process_command(MSP::msp_packet_t *cmd, MSP::msp_packet_t *reply) override;
    MSP::MSPCommandResult msp_process_out_command(uint16_t cmd_msp, MSP::sbuf_t *dst) override;

private:
    MSP::MSPCommandResult msp_process_out_fc_variant_btfl(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_fc_version_btfl(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_board_info_btfl(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_feature_config(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_board_alignment(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_mixer_config(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_rx_config(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_cf_serial_config(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_arming_config(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_rx_map(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_advanced_config(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_filter_config(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_pid_advanced(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_mode_ranges(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_boxnames(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_boxids(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_motor_config(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_motor(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_raw_imu(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_pid(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_rc_tuning(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_rc_8ch(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_rc_deadband(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_sensor_alignment(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_battery_config(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_dataflash_summary(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_sensor_config(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_voltage_meters(MSP::sbuf_t *dst);
    MSP::MSPCommandResult msp_process_out_current_meters(MSP::sbuf_t *dst);

    MSP::MSPCommandResult msp_process_in_set_pid(MSP::sbuf_t *src);
    MSP::MSPCommandResult msp_process_in_set_rc_tuning(MSP::sbuf_t *src);
    MSP::MSPCommandResult msp_process_in_set_filter_config(MSP::sbuf_t *src);
    MSP::MSPCommandResult msp_process_in_set_pid_advanced(MSP::sbuf_t *src);
    MSP::MSPCommandResult msp_process_in_set_mode_range(MSP::sbuf_t *src);
    MSP::MSPCommandResult msp_process_in_eeprom_write();
    MSP::MSPCommandResult msp_process_in_reboot();
    MSP::MSPCommandResult msp_process_in_set_arming_disabled(MSP::sbuf_t *src);
};

#endif //HAL_MSP_ENABLED
