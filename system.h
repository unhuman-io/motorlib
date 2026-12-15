#ifndef UNHUMAN_MOTORLIB_SYSTEM_H_
#define UNHUMAN_MOTORLIB_SYSTEM_H_

#ifdef __cplusplus
#include "parameter_api.h"
#include "logger.h"
#include "round_robin_logger.h"
#include "otp.h"
#include "peripheral/stm32_serial.h"
#include <cinttypes>
#include "interrupt_profiler.h"
#include "task.h"
#include "long_request.h"

void system_maintenance();
Task<void> main_maintenance_async(CycleScheduler& sched);

#ifndef TOGGLE_SCOPE_PIN
#define TOGGLE_SCOPE_PIN(X, x)
#endif

template <typename ActuatorType>
class SystemBase {
 public:
    static void run() {
        {
            char t[18];
            RTClock::power_on_date_time(t);
            logger.log(t);
        }
        // check parameter version
        if (OBOT_HASH != std::string(param->obot_hash)) {
            logger.log_printf("param version error, firmware: %s, param: %s", OBOT_HASH, param->obot_hash);
            actuator_.main_loop_.led_.set_color(LED::RED);
            actuator_.main_loop_.led_.set_mode(LED::BLINKING);
            while (1) {
                go_to_bootloader = 0xB007;
                NVIC_SystemReset();
            }
        } else {
            logger.log_printf("param version match: %s", OBOT_HASH);
        }

        actuator_.start();

        log("finished startup");

        uint32_t cpu_frequency = CPU_FREQUENCY_HZ;
        api.add_api_variable("system_count", new APIUint32((uint32_t*)&count_));
        api.add_api_variable("mode", new APIUint32((uint32_t*)&actuator_.main_loop_.mode_));
        api.add_api_variable("api_memory_used", new const APIUint32(&ParameterAPI::AllocatorBase::index_));
        api.add_api_variable("kp", new APIFloat(&actuator_.main_loop_.position_controller_.controller_.kp_));
        api.add_api_variable("kd", new APIFloat(&actuator_.main_loop_.position_controller_.controller_.kd_));
        api.add_api_variable("ki", new APIFloat(&actuator_.main_loop_.position_controller_.controller_.ki_));
        api.add_api_variable("ki_limit", new APIFloat(&actuator_.main_loop_.position_controller_.controller_.ki_limit_));
        api.add_api_variable("max", new APIFloat(&actuator_.main_loop_.position_controller_.controller_.command_max_));
        api.add_api_variable("tracking_tol", new APIFloat(&actuator_.main_loop_.position_controller_.tracking_tolerance_));
        api.add_api_variable("vlimit", new APIFloat(&actuator_.main_loop_.position_controller_.velocity_limit_));
        API_ADD_FILTER(desired_filter, SecondOrderLowPassFilter, actuator_.main_loop_.position_controller_.desired_filter_);
        api.add_api_variable("error", new const APIFloat(&actuator_.main_loop_.position_controller_.controller_.error_));
        API_ADD_FILTER(velocity_filter, SecondOrderLowPassFilter, actuator_.main_loop_.position_controller_.controller_.velocity_filter_);
        API_ADD_FILTER(output_filter, FirstOrderLowPassFilter, actuator_.main_loop_.position_controller_.controller_.output_filter_);
        api.add_api_variable("vkp", new APIFloat(&actuator_.main_loop_.velocity_controller_.controller_.kp_));
        api.add_api_variable("vki", new APIFloat(&actuator_.main_loop_.velocity_controller_.controller_.ki_));
        api.add_api_variable("vki_limit", new APIFloat(&actuator_.main_loop_.velocity_controller_.controller_.ki_limit_));
        api.add_api_variable("vmax", new APIFloat(&actuator_.main_loop_.velocity_controller_.controller_.command_max_));
        api.add_api_variable("vacceleration_limit", new APIFloat(&actuator_.main_loop_.velocity_controller_.acceleration_limit_));
        api.add_api_variable("jmax", new APIFloat(&actuator_.main_loop_.joint_position_controller_.velocity_controller_.controller_.command_max_));
        api.add_api_variable("jki_limit", new APIFloat(&actuator_.main_loop_.joint_position_controller_.velocity_controller_.controller_.ki_limit_));
        API_ADD_FILTER(vfilt, FirstOrderLowPassFilter, actuator_.main_loop_.velocity_controller_.velocity_filter_);
        API_ADD_FILTER(voutput_filt, FirstOrderLowPassFilter, actuator_.main_loop_.velocity_controller_.controller_.output_filter_);
        api.add_api_variable("cpu_frequency", new APIUint32(&cpu_frequency));
        api.add_api_variable("t__fastloop", new const APIFloat(&interrupt_stats_.fastloop.avg_total));
        api.add_api_variable("t_exec_fastloop", new const APIFloat(&interrupt_stats_.fastloop.avg_internal));
        api.add_api_variable("t_exec_mainloop", new const APIFloat(&interrupt_stats_.mainloop.avg_internal));
        api.add_api_variable("t_period_fastloop", new const APIFloat(&interrupt_stats_.fastloop.avg_period));
        api.add_api_variable("t_period_mainloop", new const APIFloat(&interrupt_stats_.mainloop.avg_period));
        api.add_api_variable("vbus", new APIFloat(&actuator_.main_loop_.status_.fast_loop.vbus));
        api.add_api_variable("phase_mode", new APICallbackUint8([]() { return actuator_.fast_loop_.get_phase_mode(); }, [](uint8_t p) { actuator_.fast_loop_.set_phase_mode(p); }));
        api.add_api_variable("va", new APIFloat(&actuator_.main_loop_.status_.fast_loop.foc_status.command.v_a));
        api.add_api_variable("vb", new APIFloat(&actuator_.main_loop_.status_.fast_loop.foc_status.command.v_b));
        api.add_api_variable("vc", new APIFloat(&actuator_.main_loop_.status_.fast_loop.foc_status.command.v_c));
        api.add_api_variable("vq", new APIFloat(&actuator_.main_loop_.status_.fast_loop.foc_status.command.v_q));
        api.add_api_variable("vd", new APIFloat(&actuator_.main_loop_.status_.fast_loop.foc_status.command.v_d));
        api.add_api_variable("ia", new APIFloat(&actuator_.fast_loop_.foc_command_.measured.i_a));
        api.add_api_variable("ib", new APIFloat(&actuator_.fast_loop_.foc_command_.measured.i_b));
        api.add_api_variable("ic", new APIFloat(&actuator_.fast_loop_.foc_command_.measured.i_c));
        api.add_api_variable("id", new APIFloat(&actuator_.main_loop_.status_.fast_loop.foc_status.measured.i_d));
        api.add_api_variable("iq", new APIFloat(&actuator_.main_loop_.status_.fast_loop.foc_status.measured.i_q));
        api.add_api_variable("i0", new APIFloat(&actuator_.main_loop_.status_.fast_loop.foc_status.measured.i_0));
        api.add_api_variable("ikp", new APIFloat(&actuator_.fast_loop_.foc_->pi_iq_.kp_));
        api.add_api_variable("iki", new APICallbackFloat([]() { return actuator_.fast_loop_.foc_->pi_iq_.ki_; },
                                                         [](float f) { if (f == 0) { actuator_.fast_loop_.foc_->pi_iq_.ki_sum_ = 0; } actuator_.fast_loop_.foc_->pi_iq_.ki_ = f; }));
        api.add_api_variable("iki_limit", new APIFloat(&actuator_.fast_loop_.foc_->pi_iq_.ki_limit_));
        api.add_api_variable("imax", new APIFloat(&actuator_.fast_loop_.foc_->pi_iq_.command_max_));
        api.add_api_variable("idkp", new APIFloat(&actuator_.fast_loop_.foc_->pi_id_.kp_));
        api.add_api_variable("idki", new APICallbackFloat([]() { return actuator_.fast_loop_.foc_->pi_id_.ki_; },
                                                          [](float f) { if (f == 0) { actuator_.fast_loop_.foc_->pi_id_.ki_sum_ = 0; } actuator_.fast_loop_.foc_->pi_id_.ki_ = f; }));
        api.add_api_variable("idki_limit", new APIFloat(&actuator_.fast_loop_.foc_->pi_id_.ki_limit_));
        api.add_api_variable("idmax", new APIFloat(&actuator_.fast_loop_.foc_->pi_id_.command_max_));
        api.add_api_variable("icmax", new APIFloat(&actuator_.fast_loop_.foc_->param_.voltage_limit));
        api.add_api_variable("idiq", new const APICallback([] {
                actuator_.fast_loop_.foc_->pi_id_.kp_ = actuator_.fast_loop_.foc_->pi_iq_.kp_;
                actuator_.fast_loop_.foc_->pi_id_.ki_ = actuator_.fast_loop_.foc_->pi_iq_.ki_;
                actuator_.fast_loop_.foc_->pi_id_.ki_limit_ = actuator_.fast_loop_.foc_->pi_iq_.ki_limit_;
                actuator_.fast_loop_.foc_->pi_id_.command_max_ = actuator_.fast_loop_.foc_->pi_iq_.command_max_;
                actuator_.fast_loop_.foc_->set_id_limit(actuator_.fast_loop_.foc_->get_iq_limit());
                return std::string("ok"); }));
        TORQUE_CONTROLLER_DEBUG_VARIABLES(api, actuator_.main_loop_.torque_controller_);
        STATE_CONTROLLER_DEBUG_VARIABLES(api, actuator_.main_loop_.state_controller_);
        api.add_api_variable("tgain", new APIFloat(&actuator_.main_loop_.torque_sensor_.gain_));
        api.add_api_variable("tbias", new APIFloat(&actuator_.main_loop_.torque_sensor_bias_));
        api.add_api_variable("torque", new const APIFloat(&actuator_.main_loop_.status_.torque));
        api.add_api_variable("t_i_correction", new const APIFloat(&actuator_.main_loop_.param_.torque_correction));
        api.add_api_variable("log", new APICallback(get_log, log));
        api.add_api_variable("old_log", new const APICallback([] { return logger.get_old_log(); }));
        api.add_api_variable("log_reset", new const APICallback([]() -> std::string { logger.reset_read_front(); return "ok"; }));
        api.add_api_variable("log_num", new const APICallbackUint32([] { return logger.num_elements(); }));
        api.add_api_variable("messages_version", new const APIStringView(MOTOR_MESSAGES_VERSION));
        api.add_api_variable("index_pos", new const APICallbackInt32([] { return actuator_.fast_loop_.encoder_.get_index_pos(); }));
        api.add_api_variable("index_received", new const APICallbackUint8([]() -> uint8_t { return actuator_.fast_loop_.encoder_.index_received(); }));
        api.add_api_variable("index_offset_measured", new const APIFloat(&actuator_.fast_loop_.motor_index_electrical_offset_measured_));
        api.add_api_variable("electrical_zero_pos", new APIInt32(&actuator_.fast_loop_.motor_electrical_zero_pos_));
        api.add_api_variable("mcpr", new const APIUint32(&param->fast_loop_param.motor_encoder.cpr));
        api.add_api_variable("ocpr", new const APIFloat(&param->main_loop_param.output_encoder.cpr));
        api.add_api_variable("irange", new const APICallbackFloat([]() { return 2048 * param->fast_loop_param.adc1_gain; }));
        api.add_api_variable("stack_free", new const APICallbackUint32(get_stack_free));
        api.add_api_variable("stack_used", new const APICallbackUint32(get_stack_used));
        api.add_api_variable("heap_free", new const APICallbackUint32(get_heap_free));
        api.add_api_variable("heap_used", new const APICallbackUint32(get_heap_used));
        api.add_api_variable("heap_current_free", new const APICallbackUint32(get_current_heap_free));
        api.add_api_variable("heap_current_used", new const APICallbackUint32(get_current_heap_used));
        api.add_api_variable("malloc", new APICallbackUint32([]() { return (uint32_t)get_heap_free() + get_heap_used(); },
                                                             [](uint32_t u) {
                try { char* volatile c = new char[u]; delete [] c; }
                catch(...) { logger.log_printf("couldn't allocate %d", u); } }));
        api.add_api_variable("vbus_min", new APIFloat(&actuator_.main_loop_.vbus_min_));
        api.add_api_variable("vbus_max", new APIFloat(&actuator_.main_loop_.vbus_max_));
        api.add_api_variable("ia_bias", new APIFloat(&actuator_.fast_loop_.ia_bias_));
        api.add_api_variable("ib_bias", new APIFloat(&actuator_.fast_loop_.ib_bias_));
        api.add_api_variable("ic_bias", new APIFloat(&actuator_.fast_loop_.ic_bias_));
        api.add_api_variable("power", new const APIFloat(&actuator_.main_loop_.status_.fast_loop.power));
        api.add_api_variable("power_avg", new const APIFloat(&actuator_.main_loop_.status_.power));
        api.add_api_variable("energy", new const APIUint32(&actuator_.main_loop_.status_.fast_loop.energy_uJ));
        api.add_api_variable("fast_log", new const APICallback([]() {
            actuator_.main_loop_.lock_status_log();
            FastLog log;
            std::string out;
            for(int i=0; i<FAST_LOG_LENGTH; i++) {
                FastLoopStatus &status = actuator_.fast_loop_.status_log_.next();
                log.timestamp = status.timestamp;
                log.electrical_position = status.foc_command.measured.motor_encoder / actuator_.fast_loop_.foc_->num_poles_;
                log.command_iq = status.foc_status.command.i_q;
                log.command_id = status.foc_status.command.i_d;
                log.measured_iq = status.foc_status.measured.i_q;
                log.measured_id = status.foc_status.measured.i_d;
                log.command_vq = status.foc_status.command.v_q;
                log.command_vd = status.foc_status.command.v_d;
                log.vbus = status.vbus;
                log.ibus = status.ibus;
                std::string s((char *) &log, sizeof(log));
                actuator_.fast_loop_.status_log_.finish();
                out += s;
            }
            actuator_.main_loop_.unlock_status_log();
            return out; }));
        api.add_api_variable("fast_log2", new const APICallback([]() {
            actuator_.main_loop_.lock_status_log();
            FastLog2 log;
            std::string out;
            for(int i=0; i<FAST_LOG_LENGTH; i++) {
                FastLoopStatus &status = actuator_.fast_loop_.status_log_.next();
                log.timestamp = status.timestamp;
                log.electrical_position = status.foc_command.measured.motor_encoder / actuator_.fast_loop_.foc_->num_poles_;
                log.measured_ia = status.foc_command.measured.i_a;
                log.measured_ib = status.foc_command.measured.i_b;
                log.measured_ic = status.foc_command.measured.i_c;
                log.command_va = status.foc_status.command.v_a;
                log.command_vb = status.foc_status.command.v_b;
                log.command_vc = status.foc_status.command.v_c;
                log.motor_encoder_flags = status.foc_command.motor_encoder_flags;
                log.mode = status.mode;
                std::string s((char *) &log, sizeof(log));
                actuator_.fast_loop_.status_log_.finish();
                out += s;
            }
            actuator_.main_loop_.unlock_status_log();
            return out; }));
        api.add_api_variable("beep", new const APICallbackFloat([]() { return 0.0f; }, [](float f) { actuator_.fast_loop_.beep_on(f); }));
        api.add_api_variable("beep_frequency", new APIFloat(&actuator_.fast_loop_.param_.beep_frequency));
        api.add_api_variable("beep_amplitude", new APIFloat(&actuator_.fast_loop_.param_.beep_amplitude));
        api.add_api_variable("zero_current_sensors", new APICallbackFloat([]() { return 0.0f; }, [](float f) { actuator_.fast_loop_.zero_current_sensors_on(f); }));
        api.add_api_variable("disable_safe_mode", new const APICallback([]() -> std::string { actuator_.main_loop_.error_mask_.all = ERROR_MASK_NONE; return "ok"; }));
        api.add_api_variable("error_mask", new APICallback([]() { return u32_to_hex(actuator_.main_loop_.error_mask_.all); },
                                                           [](std::string s) { try {
                        actuator_.main_loop_.error_mask_.all = std::stoul(s, nullptr, 16) & ERROR_MASK_ALL;}
                    catch(...) {} }));
        api.add_api_variable("help", new const APICallback([]() { return api.get_all_api_variables(); }));
        api.add_api_variable("compiler", new const APICallback([]() -> std::string { return __VERSION__; }));
        api.add_api_variable("api_length", new const APICallbackUint16([]() { return api.get_api_length(); }));
        api.add_api_variable("disable_position_limits", new APIBool(&actuator_.main_loop_.position_limits_disable_));
        api.add_api_variable("jkpj", new APIFloat(&actuator_.main_loop_.joint_position_controller_.param_.kpj));
        api.add_api_variable("motor_position_raw", new const APIFloat(&actuator_.fast_loop_.motor_position_));
        api.add_api_variable("obias", new APIFloat(&actuator_.main_loop_.output_encoder_bias_));
        api.add_api_variable("mbias", new APIFloat(&actuator_.main_loop_.motor_encoder_bias_));
        api.add_api_variable("ttgain", new const APIFloat(&actuator_.main_loop_.calibration_.torque_sensor.table_gain));
        API_ADD_FILTER(id_filter, FirstOrderLowPassFilter, actuator_.fast_loop_.foc_->id_filter_);
        API_ADD_FILTER(iq_filter, FirstOrderLowPassFilter, actuator_.fast_loop_.foc_->iq_filter_);
        API_ADD_FILTER(output_iq_filter, FirstOrderLowPassFilter, actuator_.fast_loop_.iq_filter_);
        API_ADD_FILTER(output_motor_velocity_filter, FirstOrderLowPassFilter, actuator_.fast_loop_.motor_velocity_filter_);
        API_ADD_FILTER(output_motor_position_filter, FirstOrderLowPassFilter, actuator_.fast_loop_.motor_position_filter_);
        api.add_api_variable("startup_phase_lock_current", new const APIFloat(&param->startup_param.phase_lock_current));
        api.add_api_variable("startup_mbias", new APIFloat(&actuator_.startup_motor_bias_));
        api.add_api_variable("set_startup_bias", new const APICallback([]() -> std::string { actuator_.set_bias(); return "ok"; }));
        api.add_api_variable("odir", new APIFloat(&actuator_.main_loop_.output_encoder_dir_));
        api.add_api_variable("tdir", new APIFloat(&actuator_.main_loop_.torque_sensor_dir_));
        api.add_api_variable("mdir", new APIFloat(&actuator_.fast_loop_.motor_encoder_dir_));
        //API_ADD_FILTER(output_motor_velocity_filter2, FirstOrderLowPassFilter, actuator_.main_loop_.motor_velocity_filter_);
        API_ADD_FILTER(output_motor_position_filter2, FirstOrderLowPassFilter, actuator_.main_loop_.motor_position_filter_);
        //API_ADD_FILTER(output_output_velocity_filter, FirstOrderLowPassFilter, actuator_.main_loop_.output_velocity_filter_);
        API_ADD_FILTER(output_output_position_filter, FirstOrderLowPassFilter, actuator_.main_loop_.output_position_filter_);
        API_ADD_FILTER(output_torque_filter, FirstOrderLowPassFilter, actuator_.main_loop_.torque_filter_);
        api.add_api_variable("idir", new APIFloat(&actuator_.fast_loop_.current_direction_));
        api.add_api_variable("uptime", new const APICallbackUint32(get_uptime));
        api.add_api_variable("power_on_time", new const APICallback([] {
                                 char t[9];
                                 RTClock::power_on_time(t);
                                 return std::string(t);
                             }));
        api.add_api_variable("menc", new const APIInt32(&actuator_.fast_loop_.motor_enc));
        api.add_api_variable("oenc", new const APICallbackInt32([]() { return actuator_.main_loop_.output_encoder_.get_value(); }));
        api.add_api_variable("amax", new APIFloat(&actuator_.main_loop_.admittance_controller_.torque_controller_.command_max_));
        api.add_api_variable("akp", new APIFloat(&actuator_.main_loop_.admittance_controller_.torque_controller_.kp_));
        api.add_api_variable("Tmotor_est", new const APIFloat(&actuator_.main_loop_.status_.motor_temperature_estimate));
        API_ADD_FILTER(a_output_filter, FirstOrderLowPassFilter, actuator_.main_loop_.admittance_controller_.torque_controller_.output_filter_);
        api.add_api_variable("fast_loop_status", new const APICallback([]() {
                                 FastLoopStatus status = actuator_.fast_loop_.status_.top();
                                 uint8_t len = 192;
                                 char c[len];
                                 std::snprintf(c, len, "%" PRIu32 ", %f, %f, %f, %f, %f, %f, %f, %f, %f, %f",
                                               status.timestamp,
                                               (double)status.foc_command.measured.motor_encoder,
                                               (double)status.foc_command.desired.i_q,
                                               (double)status.foc_status.measured.i_q,
                                               (double)status.foc_command.measured.i_a,
                                               (double)status.foc_command.measured.i_b,
                                               (double)status.foc_command.measured.i_c,
                                               (double)status.foc_status.command.v_a,
                                               (double)status.foc_status.command.v_b,
                                               (double)status.foc_status.command.v_c,
                                               (double)status.vbus);
                                 std::string s(c);
                                 return s;
                             }));
        api.add_api_variable("id_des", new APIFloat(&actuator_.fast_loop_.foc_command_.desired.i_d));
        api.add_api_variable("trigger_fast_log", new const APICallback([]() -> std::string { actuator_.fast_loop_.trigger_status_log(); return "triggered"; }));
        api.add_api_variable("ilimit", new APICallbackFloat([]() { return actuator_.fast_loop_.foc_->get_iq_limit(); },
                                                            [](float f) { actuator_.fast_loop_.foc_->set_iq_limit(f); }));
        api.add_api_variable("idlimit", new APICallbackFloat([]() { return actuator_.fast_loop_.foc_->get_id_limit(); },
                                                             [](float f) { actuator_.fast_loop_.foc_->set_id_limit(f); }));
        api.add_api_variable("num_poles", new APIFloat(&actuator_.fast_loop_.foc_->num_poles_));
        api.add_api_variable("timestamp", new const APICallbackUint32(get_clock));
        api.add_api_variable("mrollover", new const APICallbackFloat([]() { return actuator_.fast_loop_.get_rollover(); }));
        api.add_api_variable("gear_ratio", new const APIFloat(&param->startup_param.gear_ratio));
        api.add_api_variable("version", new const APIStringView(OBOT_VERSION));
        api.add_api_variable("obot_hash", new const APIStringView(OBOT_HASH));
        api.add_api_variable("motorlib_hash", new const APIStringView(MOTORLIB_HASH));
        api.add_api_variable("name", new const APIStringView(param->name));
        api.add_api_variable("api_timeout", new APIUint32(&api_timeout_us_));
        api.add_api_variable("notes", new const APIStringView(NOTES));
        api.add_api_variable("tuning_desired", new const APIFloat(&actuator_.main_loop_.tuning_trajectory_generator_.trajectory_value_.value));
        api.add_api_variable("dft_frequency", new const APIFloat(&actuator_.main_loop_.dft_.desired_.frequency_last_));
        api.add_api_variable("dft_desired_magnitude", new const APIFloat(&actuator_.main_loop_.dft_.desired_.magnitude_last_));
        api.add_api_variable("dft_phase", new const APIFloat(&actuator_.main_loop_.dft_.phase_));
        api.add_api_variable("dft_magnitude", new const APIFloat(&actuator_.main_loop_.dft_.magnitude_));
        api.add_api_variable("gpioa", new APICallbackHex<uint32_t>([]() { return GPIOA->IDR; }, [](uint32_t u) { GPIOA->ODR = u; }));
        api.add_api_variable("gpiob", new APICallbackHex<uint32_t>([]() { return GPIOB->IDR; }, [](uint32_t u) { GPIOB->ODR = u; }));
        api.add_api_variable("gpioc", new APICallbackHex<uint32_t>([]() { return GPIOC->IDR; }, [](uint32_t u) { GPIOC->ODR = u; }));
        api.add_api_variable("gpiod", new APICallbackHex<uint32_t>([]() { return GPIOD->IDR; }, [](uint32_t u) { GPIOD->ODR = u; }));
        api.add_api_variable("gpioe", new APICallbackHex<uint32_t>([]() { return GPIOE->IDR; }, [](uint32_t u) { GPIOE->ODR = u; }));
        api.add_api_variable("board_name", new const APICallback([]() -> std::string { return otp->version == 1 ? otp->name : ""; }));
        api.add_api_variable("board_rev", new const APICallback([]() -> std::string { return otp->version == 1 ? otp->rev : ""; }));
        api.add_api_variable("board_num", new const APIInt32(&otp->num));
        api.add_api_variable("long_packet", new const APICallback([] {
                                 char long_packet[MAX_API_DATA_SIZE + 1] = "This is a long packet test\n";
                                 int len = std::strlen(long_packet);
                                 for (int i = 0; i < MAX_API_DATA_SIZE - len; i++) {
                                     long_packet[i + len] = '0' + (i % 10);
                                 }
                                 return std::string((char*)&long_packet, sizeof(long_packet));
                             }));
        api.add_api_variable("really_long_packet", new const APICallback([] {
                                 char long_packet[MAX_API_LONG_DATA_SIZE];
                                 for (int i = 0; i < MAX_API_LONG_DATA_SIZE; i++) {
                                     long_packet[i] = '0' + (i % 10);
                                 }
                                 return std::string((char*)&long_packet, sizeof(long_packet));
                             }));
        api.add_api_variable("config", new const APIStringView(CONFIG));
        api.add_api_variable("serial", new const APIStringView(get_serial_number()));
        api.add_api_variable("olimit_max", new APIFloat(&actuator_.main_loop_.encoder_limits_.output_hard_max));
        api.add_api_variable("olimit_min", new APIFloat(&actuator_.main_loop_.encoder_limits_.output_hard_min));
        api.add_api_variable("mlimit_max", new APIFloat(&actuator_.main_loop_.encoder_limits_.motor_hard_max));
        api.add_api_variable("mlimit_min", new APIFloat(&actuator_.main_loop_.encoder_limits_.motor_hard_min));
        api.add_api_variable("msoftlimit_max", new APIFloat(&actuator_.main_loop_.encoder_limits_.motor_controlled_max));
        api.add_api_variable("msoftlimit_min", new APIFloat(&actuator_.main_loop_.encoder_limits_.motor_controlled_min));
        api.add_api_variable("is_sbank", new const APICallbackUint8([]() -> uint8_t { return (*((uint8_t*)0x1fff7802) & 0x40) == 0; }));
        api.add_api_variable("invalid_command_leak_rate_s", new APICallbackFloat([] { return actuator_.main_loop_.invalid_command_fault_.get_leak_period_s(actuator_.main_loop_.dt); },
                                                                                 [](float f) { actuator_.main_loop_.invalid_command_fault_.set_leak_period(f, actuator_.main_loop_.dt); }));
        api.add_api_variable("invalid_command_limit", new APIUint32(&actuator_.main_loop_.invalid_command_limit_));
        api.add_api_variable("invalid_command_count", new APIUint32(&actuator_.main_loop_.invalid_command_fault_.count_));
        api.add_api_variable("fault", new const APICallbackHex<uint32_t>([]() { return actuator_.main_loop_.status_.error.all; }));
        api.add_api_variable("fault_str", new const APICallback([]() {
                                 char c[600];
                                 actuator_.main_loop_.get_fault_str(c, 600);
                                 return std::string(c);
                             }));
        api.add_api_variable("go_to_bootloader", new APIHex<uint32_t>(&go_to_bootloader));

        CycleScheduler sched;

        auto stats_task = update_stats_async(sched);
        auto comms_task = process_communication_async(communication_, sched);
        auto maintenance_task = main_maintenance_async(sched);

        while (1) {
            TOGGLE_SCOPE_PIN(C, 4);
            count_++;
            sched.poll();
        }
    }
    template <typename Comms>
    static Task<void> process_communication_async(Comms& comms, CycleScheduler& sched) {
        while (1) {
            char* s = get_string();
            while (s[0] == 0) {
                co_await sched.yield();
                s = get_string();
            }

            auto response = api.parse_string(s);
            if constexpr (requires { comms.send_string_async(sched, response.c_str(), response.length()); }) {
                co_await comms.send_string_async(sched, response.c_str(), response.length());
            } else {
                comms.send_string(response.c_str(), response.length());
            }
            uint32_t t_start = get_clock();

            while (comms.send_string_active()) {
                if (get_clock() - t_start > US_TO_CPU(current_api_timeout_us_)) {
                    comms.cancel_send_string();
                    current_api_timeout_us_ = api_timeout_us_;
                }
                co_await sched.yield();
            }
        }
    }

    static Task<void> update_stats_async(CycleScheduler& sched) {
        constexpr uint32_t PERIOD_CYCLES = CPU_FREQUENCY_HZ / 10; // 10Hz
        uint32_t target_wake_time = get_clock();

        while (1) {
            target_wake_time += PERIOD_CYCLES;
            interrupt_stats_ = get_exec_stats();
            co_await sched.delay_until(target_wake_time);
        }
    }
    static void set_one_time_api_timeout_us(uint32_t us) {
        communication_.send_one_time_api_timeout_request(us);
        current_api_timeout_us_ = US_TO_CPU(us);
    }
    static void main_loop_interrupt() {
        actuator_.main_loop_.update();
    }
    static void fast_loop_interrupt() {
        actuator_.fast_loop_.update();
    }
    static void system_loop() {
        system_maintenance();
        actuator_.maintenance();
        round_robin_logger.log_data(UPTIME_INDEX, get_uptime());
    }
    static void log(std::string str) {
        logger.log(str);
    }
    static std::string get_log() {
        return logger.get_log();
    }

    // A request of the text api. One that is longer than a packet comes in several:
    // empty until the last of them.
    static char* get_string() {
        static char buf[65];
        static LongRequest long_request;
        int length = communication_.receive_string(buf);
        return long_request.receive(buf, length, [](const char* data, uint16_t data_length) {
            communication_.send_string(data, data_length);
        });
    }

    static Communication communication_;
    static ActuatorType actuator_;
    inline static ParameterAPI api{};
    inline static uint32_t count_ = 0;
    inline static uint32_t api_timeout_us_{10'000};
    inline static uint32_t current_api_timeout_us_ = api_timeout_us_;
    inline static AllProcessedStats interrupt_stats_{};
};

extern "C" {
#endif // __cplusplus

void system_init();
void system_run();
void main_loop_interrupt();
void fast_loop_interrupt();
void system_loop_interrupt();
void usb_interrupt();

#ifdef __cplusplus
}
#endif

#endif  // UNHUMAN_MOTORLIB_SYSTEM_H_
