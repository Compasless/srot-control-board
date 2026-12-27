#!/usr/bin/env python3
"""Compile actual firmware modules against deterministic host I/O boundaries.

No serial/network access. No production code is copied into fixtures. Use --source
to test the same behavioral assertions against an older checkout. The shim does
not establish physical timing, FreeRTOS scheduling or hardware correctness.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile
import sys
if sys.platform != "win32":
    import resource
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))

HERE = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('--source', type=Path, default=HERE.parents[1])
parser.add_argument('--case', action='append')
parser.add_argument('--jobs', type=int, default=4, help='cases at once when every case runs')
args = parser.parse_args()
root = args.source.resolve()
cases = {
    'icm_control': ['control/attitude_control.cpp'],
    'depth_rate_aid': ['control/depth_control.cpp'],
    'depth_filter': ['control/depth_control.cpp'],
    'depth_surface': ['control/depth_control.cpp'],
    'depth_dive': ['control/depth_control.cpp'],
    'vibration': [],
    'depth_estimator': ['control/depth_control.cpp'],
    'depth_carry': ['control/depth_control.cpp'],
    'icm_turns': ['control/attitude_control.cpp', 'control/depth_control.cpp',
                  'control/stunt.cpp', 'control/pattern.cpp', 'control/movement.cpp'],
    'auto_turn': ['control/attitude_control.cpp', 'control/depth_control.cpp',
                  'control/stunt.cpp', 'control/pattern.cpp', 'control/movement.cpp'],
    'icm_output_isolated': [],
    'icm_driver': [],
    'nav_timing': [],
    'control_trace': [],
    'flight_schedule': [],
    'icm_worker': ['control/icm_control_sample.cpp'],
    'i2c_boot_recovery': [],
    'arati': ['control/mixer.cpp','control/thrust_trim.cpp','control/allocator.cpp','control/calibration.cpp'],
    'attitude_frame': [],
    'yaw_ref': ['control/yaw_ref.cpp'],
    'imu_wire_frame': [],
    'bno_session': [],
    'imu_freshness': [],
    'baro_zero': [],
    'autotune': ['control/attitude_control.cpp','control/depth_control.cpp'],
    'autotune_icm': ['control/attitude_control.cpp','control/depth_control.cpp'],
    'motor_tune': ['control/mixer.cpp', 'control/thrust_trim.cpp', 'control/allocator.cpp'],
    'motor_tune_arati7': ['control/mixer.cpp', 'control/thrust_trim.cpp', 'control/allocator.cpp'],
    'rpm_freshness': [],
    'pico_config': [],
    'pico_pi': [],
    'rpm_direction': [],
    'velocity_receiver': [],
    'pico_usb': [],
    'pico_health': [],
    'arm_chirp': [],
    'wire_budget': [],
    'companion_link': [],
    'thruster_recovery': ['control/mixer.cpp', 'control/thrust_trim.cpp'],
    'arming': ['control/arming.cpp'],
    'arming_icm_bench': ['control/arming.cpp'],
    'arming_icm_control': ['control/arming.cpp'],
    'arming_icm_arati': ['control/arming.cpp'],
    'arming_icm_isolated': ['control/arming.cpp'],
    'arming_rmt': ['control/arming.cpp'],
    'stunt': ['control/stunt.cpp', 'control/attitude_control.cpp'],
    'manoeuvre': [],
    'trim': ['control/attitude_control.cpp', 'control/depth_control.cpp', 'control/feedforward.cpp'],
    'rate_feedforward': ['control/attitude_control.cpp'],
    'pid_limits': ['control/attitude_control.cpp', 'control/depth_control.cpp'],
    'dshot': ['drivers/dshot_out.cpp'],
    'mission': ['comms/mission.cpp'],
    'second_board': [],
    'espnow': ['drivers/espnow_link.cpp'],
    'power_witness': [],
    'reversal_gate': [],
    'calibration_reports': ['control/calibration.cpp','control/mixer.cpp','control/thrust_trim.cpp'],
    'calibration_reports_arati7': ['control/calibration.cpp','control/mixer.cpp','control/thrust_trim.cpp','control/allocator.cpp'],
    'inbox': ['comms/command_inbox.cpp'],
    'persistence': ['control/calibration.cpp','control/mixer.cpp','control/thrust_trim.cpp'],
    'persistence_icm': ['control/calibration.cpp','control/mixer.cpp','control/thrust_trim.cpp'],
    'movement': ['control/movement.cpp','control/stunt.cpp','control/attitude_control.cpp'],
    'movement_distance': ['control/movement.cpp','control/stunt.cpp','control/attitude_control.cpp'],
    'movement_fused': ['control/movement.cpp','control/stunt.cpp','control/attitude_control.cpp','comms/mission.cpp',
                       'control/dead_reckoning.cpp'],
    'move_token': ['comms/mavlink_bridge.cpp'],
    'parser': ['comms/mavlink_bridge.cpp'],
    'disarm': ['control/mixer.cpp','control/thrust_trim.cpp'],
    'surface': [],
    'pattern': ['control/pattern.cpp', 'control/attitude_control.cpp', 'control/depth_control.cpp'],
    'channel_selectors': [],
    'flare_order': [],
    'named_value': [],
    'packed_values': [],
    'message_requests': [],
    'message_requests_fused': [],
    'esc_diagnostics': [],
    'leak_report': [],
    'status_queue': [],
    'pico_stall': [],
    'authority': ['control/mixer.cpp','control/thrust_trim.cpp','control/attitude_control.cpp','control/depth_control.cpp'],
    'authority_arati7': ['control/mixer.cpp','control/thrust_trim.cpp','control/attitude_control.cpp','control/depth_control.cpp','control/allocator.cpp'],
    'authority_icm': ['control/mixer.cpp','control/thrust_trim.cpp','control/attitude_control.cpp','control/depth_control.cpp','control/allocator.cpp'],
    'manual_axes': [],
    'manual_control': ['comms/mavlink_bridge.cpp'],
    'download_telemetry': [],
    'analog_cadence': [],
    'pca_health': [],
    'bias_carry': [],
    'heal_gate': [],
}
unknown = set(args.case or ()) - set(cases)
if unknown:
    parser.error(f'no such case: {sorted(unknown)}')
if not args.case and args.jobs > 1:
    # Every case is its own compile and run in its own folder: one process each.
    from concurrent.futures import ThreadPoolExecutor
    def one(name):
        return subprocess.run([sys.executable, __file__, '--source', str(args.source), '--case', name],
                              text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    with ThreadPoolExecutor(args.jobs) as pool:
        runs = list(zip(cases, pool.map(one, cases)))
    for _, run in runs:
        print(run.stdout, end='')
    bad = [name for name, run in runs if run.returncode or f'{name}: PASS' not in run.stdout]
    print(f'{len(runs) - len(bad)} of {len(runs)} cases passed' + (f'; FAIL {bad}' if bad else ''))
    sys.exit(bool(bad))
failed = []
for name, modules in cases.items():
    if args.case and name not in args.case:
        continue
    with tempfile.TemporaryDirectory(prefix='hengla-'+name+'-') as d:
        binary=Path(d)/(name + (".exe" if sys.platform == "win32" else ""))
        if name == 'flight_schedule':
            for task in ('control_loop', 'dshot_rmt'):
                source = (root/f'src/tasks/task_{task}.cpp').read_text()
                end = source.rindex('        vTaskDelayUntil(&last, period);')
                start = source.rindex('#ifdef SROT_ICM42605', 0, end)
                (Path(d)/f'{task}.inc').write_text(source[start:source.index('#endif', end)+6])
        if name == 'nav_timing':
            source = (root/'src/comms/mav_stream.cpp').read_text()
            start = source.index('static void sendNavTiming(')
            (Path(d)/'nav_timing.inc').write_text(source[start:source.index('\n}\n#endif', start)+2])
            assert 'sendNavTiming(now, iv_nvf);' in source[source.index('void update(',start):]
        if name == 'icm_driver':
            source = (root/'src/drivers/icm42605.cpp').read_text()
            start = source.index('constexpr uint8_t identity')
            regs = source[start:source.index('constexpr TickType_t transactionWait',start)]
            start = source.index('void IRAM_ATTR dataReady(')
            interrupt = source[start:source.index('enum class ReadResult',start)]
            start = source.index('bool setField(')
            acquisition = source[start:source.index('} // namespace', start)]
            start = source.index('bool service(Sample& sample)')
            service = source[start:source.index('uint32_t missed()',start)]
            (Path(d)/'icm_driver.inc').write_text(regs + interrupt + acquisition + service)
        if name == 'icm_output_isolated':
            source = (root/'src/drivers/thruster_link.cpp').read_text()
            start = source.index('void begin()')
            (Path(d)/'icm_output_isolated.inc').write_text(source[start:source.index('void sendConfig(', start)])
        if name == 'arati':
            source = (root/'src/tasks/task_lora_sd.cpp').read_text()
            start = source.index('    if (slow_slot) {\n        StateLock lock(g_state.mtx_thrusters')
            (Path(d)/'arati_radio.inc').write_text(source[start:source.index('    t.boot_id', start)])
            source = (root/'src/pico/main.cpp').read_text()
            start = source.index('    // ---- decide the raw DShot 3D value per channel')
            (Path(d)/'arati_pico.inc').write_text(source[start:source.index('    // ---- output + telemetry', start)])
            source = (root/'src/tasks/task_dshot_rmt.cpp').read_text()
            start = source.index('        // Enforce the shared snapshot')
            (Path(d)/'arati_backend.inc').write_text(source[start:source.index('#if THRUSTER_BACKEND', start)])
            source = (root/'src/drivers/thruster_link.cpp').read_text()
            start = source.index('void send(')
            (Path(d)/'arati_send.inc').write_text(source[start:source.index('void sendConfig(', start)])
        if name == 'i2c_boot_recovery':
            source = (root / 'src/main.cpp').read_text(encoding='utf-8')
            start = source.index('static bool waitForI2cClock(')
            end = source.index('// The single global shared state', start)
            (Path(d) / 'i2c_boot_recovery.inc').write_text(source[start:end])
        if name == 'baro_zero':
            source = (root/'src/tasks/task_sensor_read.cpp').read_text()
            start = source.index('        if (baro_new) {')
            (Path(d)/'baro_zero.inc').write_text(source[start:source.index('        // --- Battery / discrete', start)])
            start = source.index('            if (baro_new) {\n                s.depth_m')
            (Path(d)/'baro_publish.inc').write_text(source[start:source.index('            // Battery source', start)])
        if name in ('companion_link', 'move_token', 'movement', 'movement_distance', 'movement_fused'):
            source = (root/'src/comms/mav_commands.cpp').read_text()
            start = source.index('static std::atomic<uint32_t> s_gcs_last_ms')
            (Path(d)/'companion_link.inc').write_text(source[start:source.index('static uint32_t s_received_ms', start)])
        if name == 'arm_chirp':
            source = (root/'src/tasks/task_buzzer.cpp').read_text()
            start = source.index('        if (armed != prev_armed) {')
            end = source.index('        // --- Pico link lost', start)
            (Path(d)/'buzzer_arm_edge.inc').write_text(source[start:end])
        if name == 'wire_budget':
            source = (root/'src/drivers/bno085.cpp').read_text()
            start = source.index('        constexpr uint16_t bnoReadTimeoutMs')
            (Path(d)/'bno_read_budget.inc').write_text(source[start:source.index(';', start) + 1])
            source = (root/'src/tasks/task_sensor_read.cpp').read_text()
            start = source.index('    Wire.setTimeOut(', source.index('#ifdef SROT_ICM42605'))
            (Path(d)/'sensor_wire_budget.inc').write_text(source[start:source.index(';', start) + 1])
        if name == 'pico_health':
            source = (root/'src/tasks/task_dshot_rmt.cpp').read_text()
            start = source.index('        bool pico_reboot = false;')
            (Path(d)/'pico_reset_notice.inc').write_text(source[start:source.index('        tl_identity_t identity', start)])
            start = source.index('        bool link_now = thruster_link::linkOk();')
            end = source.index('        prev_link = link_now;', start) + len('        prev_link = link_now;')
            (Path(d)/'pico_link_notice.inc').write_text(source[start:end])
        if name == 'thruster_recovery':
            source = (root/'src/pico/main.cpp').read_text()
            start = source.index('    const uint32_t last_cmd_ms = s_last_cmd_ms;', source.index('void loop()'))
            (Path(d)/'pico_link_age.inc').write_text(source[start:source.index('    bool estop', start)])
            start = source.index('    static ThrusterStartupNeutral startup_neutral;')
            (Path(d)/'pico_startup.inc').write_text(source[start:source.index('    int16_t rpm[TL_NUM_THRUSTERS];', start)])
            start = source.index('    // ---- decide the raw DShot 3D value per channel')
            (Path(d)/'pico_startup_outputs.inc').write_text(source[start:source.index('    // ---- output + telemetry', start)])
            source = (root/'src/tasks/task_dshot_rmt.cpp').read_text()
            start = source.index('        const auto recovery_output = recovery.update(')
            (Path(d)/'recovery_update.inc').write_text(source[start:source.index(';', start) + 1])
            start = source.index('        bool pico_armed = armed;')
            (Path(d)/'recovery_neutral.inc').write_text(source[start:source.index('        // Closed-loop RPM', start)])
            source = (root/'src/tasks/task_control_loop.cpp').read_text()
            (Path(d)/'recovery_input.inc').write_text(source[source.index('struct LoopIn {'):source.index('static void readInputs')])
            start = source.index('#if THRUSTER_BACKEND == THRUSTER_PICO\n        if (in.armed && in.pico_recovery_pending && !kill_inhibit)')
            assert start > source.index('bool safe = safety_monitor::ok(')
            (Path(d)/'recovery_surface.inc').write_text(source[start:source.index('#endif', start)])
            # Complete the preprocessor guard inside the extracted production block.
            with (Path(d)/'recovery_surface.inc').open('a') as stream:
                stream.write('#endif\n')
            start = source.index('                g_state.thrusters.pico_recovery_ack =')
            end = source.index(';', start) + 1
            (Path(d)/'recovery_publish_ack.inc').write_text(source[start:end])
        if name=='manual_control':
            source=(root/'src/comms/mav_commands.cpp').read_text()
            start=source.index('static uint16_t s_prev_buttons')
            (Path(d)/'manual_control.inc').write_text(source[start:source.index('static void onSetMode(',start)])
            source=(root/'src/comms/mav_stream.cpp').read_text()
            snap=source[source.index('struct Snap {'):source.index('// (Thruster stalls')]
            start=source.index('static PackedNames s_packed;')
            (Path(d)/'pilot_reporting.inc').write_text(snap+source[start:source.index('static bool trySendStatusText(',start)])
        if name=='status_queue':
            source=(root/'src/comms/mav_stream.cpp').read_text()
            start=source.index('static bool trySendStatusText(')
            (Path(d)/'status_queue.inc').write_text(source[start:source.index('// --- QGC compass-cal',start)])
        if name=='rpm_direction':
            source=(root/'src/pico/main.cpp').read_text()
            start=source.index('static const int32_t RPM_SIGN_FLIP_MAX')
            (Path(d)/'rpm_direction.inc').write_text(source[start:source.index('// A signed throttle level',start)])
        if name=='pico_pi':
            source=(root/'src/pico/main.cpp').read_text()
            start=source.index('static bool rpmFeedbackFresh(')
            (Path(d)/'pico_pi.inc').write_text(source[start:source.index('// Driver recreation resets',start)])
            start=source.index('static inline int16_t levelToDshotRaw(')
            (Path(d)/'pico_level_raw.inc').write_text(source[start:source.index('static bool rpmFeedbackFresh(',start)])
            start=source.index('    int16_t rv[TL_NUM_THRUSTERS]')
            (Path(d)/'pico_pi_output.inc').write_text(source[start:source.index('    // ---- output + telemetry',start)])
            start=source.index('            case BidirDshotTelemetryType::ERPM:')
            (Path(d)/'pico_pi_observe.inc').write_text(source[start:source.index('            setRpmDirection(i,',start)])
            start=source.index('            if (armed && rpm_mode && g_rpm_loop && (')
            (Path(d)/'pico_pi_warning.inc').write_text(source[start:source.index('            // fault:',start)])
        if name=='pico_config':
            source=(root/'src/pico/main.cpp').read_text()
            start=source.index('static tl_cfg_t s_pending_cfg')
            (Path(d)/'pico_config_accept.inc').write_text(source[start:source.index('// Map our protocol',start)])
            start=source.index('    if (s_config_pending) {')
            (Path(d)/'pico_config_apply.inc').write_text(source[start:source.index('    mutex_exit(&s_mtx);',start)])
        if name in ('rpm_freshness', 'pico_usb'):
            source=(root/'src/pico/main.cpp').read_text()
            start=source.index('static uint16_t s_tc_erpm')
            (Path(d)/'pico_counters.inc').write_text(source[start:source.index('// ESC beacon beep',start)])
        if name=='rpm_freshness':
            source=(root/'src/drivers/thruster_link.cpp').read_text()
            start=source.index('bool poll(')
            invalidate=source[source.index('static tl_esc_stats_t s_esc_stats'):source.index('void begin()')]
            (Path(d)/'rpm_poll.inc').write_text(invalidate+source[start:source.index('// "SILENT"',start)])
            start=source.index('void resyncRx(')
            reset=source.index('uint32_t picoResetSequence()')
            (Path(d)/'rpm_resync.inc').write_text(source[start:source.index('uint32_t flapCount()',start)]
                                                   +source[reset:source.index('}',reset)+1])
            source=(root/'src/pico/main.cpp').read_text()
            start=source.index('static void sendBuildIdentity(')
            (Path(d)/'pico_identity_send.inc').write_text(source[start:source.index('static void sendRpmEvidence(',start)])
            start=source.index('static void sendRpmEvidence(')
            (Path(d)/'pico_evidence_send.inc').write_text(source[start:source.index('void loop1()',start)])
            start=source.index('struct Shared {')
            (Path(d)/'pico_shared.inc').write_text(source[start:source.index('static tl_cfg_t s_pending_cfg',start)])
            start=source.index('static uint8_t s_driver_mask =')
            (Path(d)/'pico_drivers.inc').write_text(source[start:source.index('// Only core 0 can latch',start)])
            start=source.index('    initDrivers(',source.index('void setup()'))
            (Path(d)/'pico_driver_boot.inc').write_text(source[start:source.index('\n',start)])
            start=source.index('static void selectDshotPad(')
            (Path(d)/'pico_pad.inc').write_text(source[start:source.index('// Driver recreation', start)])
            start=source.index('            const uint8_t bit = 1u << i;',source.index('    // ---- output + telemetry'))
            (Path(d)/'edt_observe.inc').write_text(source[start:source.index('            switch (packet)',start)])
            start=source.index('            const bool answering = s_last_tlm_ms')
            (Path(d)/'edt_send.inc').write_text(source[start:source.index('            bool present = answering;',start)])
            source=(root/'src/comms/mav_stream.cpp').read_text()
            start=source.index('static void sendPicoBuildIdentity(')
            (Path(d)/'pico_identity_publish.inc').write_text(source[start:source.index('static void configBanner(',start)])
            source=(root/'src/tasks/task_dshot_rmt.cpp').read_text()
            start=source.index('                if (fresh) {')
            end=source.index('                g_state.thrusters.link_ok',start)
            (Path(d)/'rpm_publish.inc').write_text(source[start:end])
            start=source.index('                      for (int i = 0; i < NUM_THRUSTERS; ++i) {', source.index('// Only learn while armed'))
            (Path(d)/'rpm_learning_mask.inc').write_text(source[start:source.index('                  } else {',start)])
        if name in ('motor_tune', 'motor_tune_arati7'):
            source=(root/'src/tasks/task_control_loop.cpp').read_text()
            start=source.index('            if (armed && am >= 0 && am < NUM_THRUSTERS)')
            (Path(d)/'motor_tune_output.inc').write_text(source[start:source.index('\n',start)])
        if name in ('message_requests', 'message_requests_fused'):
            source=(root/'src/comms/mav_stream.cpp').read_text()
            snap=source[source.index('struct Snap {'):source.index('// (Thruster stalls')]
            senders=source[source.index('static void sendEscStatus('):source.index('// Packed for a listener')]
            version=source[source.index('bool sendAutopilotVersion('):source.index('// COMMAND_ACK addressed back')]
            (Path(d)/'requested_messages.inc').write_text(snap+senders+version)
            start=source.index('    if (now - t_hb >= iv_hb',source.index('void update(uint32_t now)'))
            (Path(d)/'scheduled_heartbeat.inc').write_text(source[start:source.index('\n',start)])
            source=(root/'src/comms/mav_commands.cpp').read_text()
            helper=source[source.index('static bool integerInRange('):source.index('// p[0..6]')]
            case=source[source.index('        case MAV_CMD_REQUEST_MESSAGE:'):source.index('        case MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:')]
            (Path(d)/'request_case.inc').write_text(case)
            (Path(d)/'integer_range.inc').write_text(helper)
            (Path(d)/'timesync.inc').write_text(source[source.index('static void onTimesync('):source.index('void handle(')])
            start=source.index('        case MAVLINK_MSG_ID_TIMESYNC:')
            (Path(d)/'timesync_case.inc').write_text(source[start:source.index('        case MAVLINK_MSG_ID_COMMAND_LONG:',start)])
        if name=='manoeuvre':
            source=(root/'src/comms/mav_commands.cpp').read_text()
            start=source.index('static uint8_t startManoeuvre(')
            (Path(d)/'manoeuvre_admission.inc').write_text(source[start:source.index('// --- command dispatch',start)])
            source=(root/'src/comms/mav_stream.cpp').read_text()
            start=source.index('static bool sendMoveAck(')
            end=source.index('struct MoveReceipt',start)
            result=source.index('static uint8_t moveResult(')
            result_end=source.index('// Completion is explicit',result)
            report=source.index('bool repeatManoeuvreAck(')
            (Path(d)/'manoeuvre_reporting.inc').write_text(source[start:end]+source[result:result_end]+source[report:source.index('// --- runtime stream rates',report)])
        if name=='stunt':
            source=(root/'src/tasks/task_control_loop.cpp').read_text()
            start=source.index('                bool running = stunt::update(')
            end=source.index('            } else if (in.mode == FlightMode::PATTERN)',start)
            (Path(d)/'stunt_output.inc').write_text(source[start:end])
        if name=='imu_wire_frame':
            source=(root/'src/comms/mav_stream.cpp').read_text()
            start=source.index('static bool sendScaledImu(')
            (Path(d)/'scaled_imu.inc').write_text(source[start:source.index('#ifdef SROT_ICM42605',start)])
            source=(root/'src/drivers/bno085.cpp').read_text()
            start=source.index('            {', source.index('case SH2_LINEAR_ACCELERATION:'))
            (Path(d)/'linear_report.inc').write_text(source[start:source.index('            out.linear_stamp_ms',start)])
        if name in ('attitude_frame', 'imu_freshness', 'yaw_ref'):
            source=(root/'src/drivers/bno085.cpp').read_text()
            start=source.index('static bool decodeAttitude(')
            (Path(d)/'attitude_decode.inc').write_text(source[start:source.index('bool begin()',start)])
        if name=='bno_session':
            source=(root/'src/drivers/bno085.cpp').read_text()
            start=source.index('class BnoSession')
            end=source.index('static bool s_ok', start)
            helpers=source.index('static bool connect()')
            helpers_end=source.index('// Express the relative game attitude', helpers)
            poll=source.index('bool poll(Sample& out)')
            poll_end=source.index('static void handleReport(', poll)
            (Path(d)/'bno_session.inc').write_text(source[start:end]+source[helpers:helpers_end])
            (Path(d)/'bno_poll.inc').write_text(source[poll:poll_end])
        if name=='imu_freshness':
            source=(root/'src/drivers/bno085.cpp').read_text()
            start=source.index('static void handleReport(void*, sh2_SensorEvent_t* event) {')
            seq=source.index('static uint32_t s_lost_reports')
            seq_end=source.index('\n}\n', source.index('static void countSequence', seq))+3
            (Path(d)/'imu_events.inc').write_text(source[seq:seq_end]+source[start:source.index('bool healthy()',start)])
            start=source.index('        out.invalidate();',source.index('if (s_bno.wasReset())'))
            (Path(d)/'imu_reset.inc').write_text(source[start:source.index('        // The part needs',start)])
            source=(root/'src/tasks/task_control_loop.cpp').read_text()
            start=source.index('        in.imu_ok = in.imu_ok && in.imu_attitude_stamp_ms')
            (Path(d)/'imu_control_gate.inc').write_text(source[start:source.index('        const int kill_state',start)])
        if name in ('imu_freshness', 'icm_worker'):
            source=(root/'src/tasks/task_sensor_read.cpp').read_text()
            start=source.index('            if (imu_new) {',source.index('// --- Publish under'))
            (Path(d)/'imu_publish.inc').write_text(source[start:source.index('            if (baro_new)',start)])
        if name=='icm_worker':
            start=source.index('        // Publish tilt before pressure')
            assert source.index('bool imu_new = bno085::poll(') < start < source.index('bar30::poll(')
            (Path(d)/'icm_reference.inc').write_text(source[start:source.index('#endif',start)])
            source=(root/'src/tasks/task_icm_read.cpp').read_text()
            start=source.index('        const uint32_t estimateNow = micros();')
            (Path(d)/'icm_worker_health.inc').write_text(source[start:source.index('        const bool holdover',start)])
            start=source.index('        controlSample.stamp_us = ')
            (Path(d)/'icm_control_sample.inc').write_text(source[start:source.index('\n#else',start)])
            start=source.index('                const uint32_t nowUs = micros();')
            end=source.index('            }\n        }\n        // Wake on a conversion edge.',start)
            (Path(d)/'icm_worker_publish.inc').write_text(source[start:end])
            source=(root/'src/tasks/task_control_loop.cpp').read_text()
            start=source.index('        const rotation::Vector rawRates')
            end=source.index('\n#endif\n        const int kill_state', start)
            (Path(d)/'icm_rate_history.inc').write_text(source[start:end])
        if name in ('calibration_reports', 'calibration_reports_arati7'):
            commands=(root/'src/comms/mav_commands.cpp').read_text()
            base=commands.index('static uint8_t disarmedGate(')
            guard_end=commands.index('// Modes the GCS dropdown',base)
            (Path(d)/'sensor_calibration_admission.inc').write_text(commands[base:guard_end])
            source=(root/'src/comms/mav_stream.cpp').read_text()
            start=source.index('static bool trySendStatusText(')
            end=source.index('// --- public ',start)
            (Path(d)/'calibration_reporting.inc').write_text(source[start:end])
        if name=='inbox':
            source=(root/'src/comms/mav_commands.cpp').read_text()
            start=source.index('bool enqueueLoRa(')
            end=source.index('static void servicePersistence(',start)
            (Path(d)/'inbox_dispatch.inc').write_text(source[start:end])
            start=source.index('static bool setArmed(bool armed) {')
            end=source.index('// Source of the in-flight', start)
            (Path(d)/'inbox_arming.inc').write_text(source[start:end])
        if name in ('inbox', 'persistence', 'persistence_icm'):
            source=(root/'src/comms/params.cpp').read_text()
            start=source.index('static bool paramValueValid(')
            end=source.index('static uint16_t s_invalid_stored_count',start)
            (Path(d)/'param_value_valid.inc').write_text(source[start:end])
            start=source.index('static bool s_pending_write[')
            (Path(d)/'params_pending.inc').write_text(source[start:source.index('static char  s_names',start)])
            start=source.index('bool persistenceAllowed(')
            (Path(d)/'params_set.inc').write_text(source[start:source.index('static bool saveAll(')])
            if name == 'persistence_icm':
                start=source.index('    { "ATC_ACC_R_MAX"')
                (Path(d)/'icm_accel_params.inc').write_text(source[start:source.index('#endif',start)])
        if name in ('persistence', 'persistence_icm'):
            source=(root/'src/comms/params.cpp').read_text()
            start=source.index('    { "DEPTH_P",')
            end=source.index('\n',source.index('    { "DEPTH_D",',start))
            axes = source.index('    { "ATUNE_AXES",')
            (Path(d)/'depth_params.inc').write_text(source[start:end] + '\n' + source[axes:source.index('\n',axes)])
            start=source.index('static uint16_t s_invalid_stored_count')
            (Path(d)/'params_stored.inc').write_text(source[start:source.index('void init()',start)])
            start=source.index('void resetAllToDefaults(')
            (Path(d)/'params_reset.inc').write_text(source[start:source.index('uint16_t count(',start)])
            start=source.index('static bool saveAll(')
            (Path(d)/'params_save.inc').write_text(source[start:source.index('}  // namespace params',start)])
            source=(root/'src/comms/mav_commands.cpp').read_text()
            start=source.index('static void servicePersistence(')
            (Path(d)/'persistence_service.inc').write_text(source[start:source.index('void update(',start)])
            start=source.index('        case MAV_CMD_PREFLIGHT_STORAGE:')
            (Path(d)/'storage_command.inc').write_text(source[start:source.index('        case MAV_CMD_DO_SET_SERVO:',start)])
        if name in ('calibration_reports', 'calibration_reports_arati7'):
            source=(root/'src/comms/params.cpp').read_text()
            start=source.index('bool persistenceAllowed(')
            (Path(d)/'persistence_gate.inc').write_text(source[start:source.index('static bool persistOne(',start)])
        if name == 'pico_usb':
            source=(root/'src/pico/main.cpp').read_text()
            start=source.index('static std::atomic<bool> servicing')
            (Path(d)/'pico_service.inc').write_text(source[start:source.index('static void serviceUsb()',start)])
            start=source.index('    static uint32_t dbg_ms = 0;')
            (Path(d)/'pico_usb.inc').write_text(source[start:source.index('    rp2040.wdt_reset();',start)])
        if name == 'velocity_receiver':
            source=(root/'src/tasks/task_mavlink.cpp').read_text()
            start=source.index('static vision_speed_bench::Receiver s_speed_bench;')
            end=source.index('\n#endif\n\n// Reset reason',start)
            (Path(d)/'velocity_receiver.inc').write_text(source[start:end])
        if name=='move_token':
            source=(root/'src/comms/mav_commands.cpp').read_text()
            start=source.index('static void ackCommand(')
            (Path(d)/'request_replies.inc').write_text(source[start:source.index('static uint8_t dispatchArmingCommand(',start)])
            start=source.index('static uint8_t dispatchCommand(')
            end=source.index('    switch (command) {',start)+len('    switch (command) {')
            (Path(d)/'dispatch_guard.inc').write_text(source[start:end])
            start=source.index('static void onCommandLong(')
            (Path(d)/'command_handlers.inc').write_text(source[start:source.index('static void onParamSet(',start)])
            start=source.index('static void onParamSet(')
            (Path(d)/'param_target.inc').write_text(source[start:source.index('    char name[17];',start)])
            start=source.index('static void onSetMode(')
            (Path(d)/'mode_handler.inc').write_text(source[start:source.index('static void onTimesync(',start)])
            start=source.index('static bool isSupportedMode(')
            (Path(d)/'mode_admission.inc').write_text(source[start:source.index('// Toggle/set',start)])
            start=source.index('        case MAV_CMD_DO_SET_MODE:')
            (Path(d)/'mode_command.inc').write_text(source[start:source.index('        case MAV_CMD_SROT_MOVE:',start)])
        if name in ('movement', 'movement_distance', 'movement_fused', 'move_token'):
            source=(root/'src/comms/mav_stream.cpp').read_text()
            chunks=[source[source.index('struct Snap {'):source.index('// (Thruster stalls')],
                    source[source.index('static bool sendHeartbeat('):source.index('static bool sendAttitude(')],
                    source[source.index('void sendHeartbeatNow('):source.index('void sendBootIdentity(')],
                    source[source.index('static bool sendMoveAck('):source.index('// --- runtime stream rates')]]
            (Path(d)/'move_reporting.inc').write_text('\n'.join(chunks))
            source=(root/'src/comms/mav_commands.cpp').read_text()
            start=source.index('        case MAV_CMD_SROT_MOVE:')
            end=source.index('        case MAV_CMD_DO_MOTOR_TEST:',start)
            (Path(d)/'move_command.inc').write_text(source[start:end])
            helper_start=source.index('static bool integerInRange(')
            helper_end=source.index('// p[0..6]',helper_start)
            (Path(d)/'move_command_validation.inc').write_text(source[helper_start:helper_end])
            source=(root/'src/tasks/task_control_loop.cpp').read_text()
            start=source.index('        if (in.mode == FlightMode::AUTO && in.mv_seq != prev_mv_seq &&\n            in.mv_seq != in.mv_retired_seq) {')
            end=source.index('        // Tune modes.',start)
            (Path(d)/'move_start.inc').write_text(source[start:end])
            start=source.index('        {\n            bool now_active =')
            end=source.index('#ifdef SROT_ICM42605\n        nav_timing::profile(',start)
            (Path(d)/'move_publish.inc').write_text(source[start:end])
        if name in ('authority', 'authority_arati7', 'authority_icm'):
            # The flight loop's own lines, so a loop that stops handing the mixer's
            # answer back to the controllers fails here and not in the water.
            source=(root/'src/tasks/task_control_loop.cpp').read_text()
            start=source.index('            const rotation::Vector requestedTorque')
            end=source.index('            mixer::toDshot(norm',start)
            (Path(d)/'flight_mix.inc').write_text(source[start:end])
        if name=='depth_estimator':
            source=(root/'src/tasks/task_control_loop.cpp').read_text()
            start=source.index('        const bool depthAidFresh')
            (Path(d)/'depth_aid_gate.inc').write_text(source[start:source.index('\n        depth::setVerticalAcceleration',start)]+'\n')
        if name=='disarm':
            source=(root/'src/tasks/task_control_loop.cpp').read_text()
            (Path(d)/'loop_input.inc').write_text(source[source.index('struct LoopIn {'):source.index('static void readInputs')])
            (Path(d)/'disarm_edge.inc').write_text(source[source.index('        if (!in.armed && prev_armed) {'):source.index('        prev_armed = in.armed;')])
            (Path(d)/'motor_test.inc').write_text(source[source.index('        bool test_active ='):source.index('        } else if (mt_active) {')]+'        }\n')
            anchor='        // Disarm dominates every demand producer'
            gate=source[source.index(anchor):source.index('        // --- Publish thruster demand')] if anchor in source else ''
            (Path(d)/'publisher_gate.inc').write_text(gate)
            source=(root/'src/tasks/task_dshot_rmt.cpp').read_text()
            anchor='        // Enforce the shared snapshot'
            gate=source[source.index(anchor):source.index('#if THRUSTER_BACKEND',source.index(anchor))] if anchor in source else ''
            (Path(d)/'backend_gate.inc').write_text(gate)
        if name=='channel_selectors':
            source=(root/'src/comms/mav_commands.cpp').read_text()
            helper=source[source.index('static bool integerInRange('):source.index('// p[0..6]')] if 'static bool integerInRange(' in source else ''
            (Path(d)/'selector_helper.inc').write_text(helper)
            chunks=[]
            for begin,end in [('MAV_CMD_DO_MOTOR_TEST','MAV_CMD_PREFLIGHT_CALIBRATION'),
                              ('MAV_CMD_DO_SET_SERVO','MAV_CMD_USER_1')]:
                start=source.index('        case '+begin+':')
                chunks.append(source[start:source.index('        case '+end+':',start)])
            (Path(d)/'selector_cases.inc').write_text('\n'.join(chunks))
        if name=='surface':
            source=(root/'src/tasks/task_control_loop.cpp').read_text()
            owner=source.index('static bool companionOwnsAutoMove(')
            (Path(d)/'companion_move_owner.inc').write_text(source[owner:source.index('// Local snapshot',owner)])
            start=source.index('        // --- Failsafes')
            end=source.index('        // --- In-flight IMU health:', start)
            (Path(d)/'surface.inc').write_text(source[start:end])
        if name=='pattern':
            source=(root/'src/comms/mav_commands.cpp').read_text()
            gate=source.index('static uint8_t manoeuvreDepthGate(')
            gate_end=source.index('// Modes the GCS dropdown', gate)
            start_helper=source.index('static uint8_t startManoeuvre(')
            end_helper=source.index('// --- command dispatch',start_helper)
            (Path(d)/'pattern_admission.inc').write_text(source[gate:gate_end]+source[start_helper:end_helper])
            start=source.index('        case MAV_CMD_USER_1:')
            end=source.index('        case MAV_CMD_USER_5:', start)
            (Path(d)/'pattern_commands.inc').write_text(source[start:end])
        if name=='packed_values':
            source=(root/'src/comms/mav_stream.cpp').read_text()
            start=source.index('static PackedNames s_packed;')
            text=source[start:source.index('static void sendPilotSource(',start)]
            start=source.index('struct StreamRate {')
            text+=source[start:source.index('// CONFIG BANNER',start)]
            start=source.index('    s_packed.flush(sendTunnel);')
            names='    if (linkQuiet()) s_packed.tell(now, sendTunnel);\n'
            # The names go before the batch that would fill the link with whole values.
            assert source.index(names)<source.index('batch.drain(now, linkQuiet')<start
            text+='static void endOfPass(uint32_t now) {\n'+names+source[start:source.index('\n}\n',start)]+'\n}\n'
            (Path(d)/'packed_values.inc').write_text(text)
        if name=='named_value':
            source=(root/'src/comms/mav_stream.cpp').read_text()
            start=source.index('static PackedNames s_packed;')
            end=source.index('static void sendPilotSource(',start)
            (Path(d)/'send_named.inc').write_text(source[start:end])
        if name=='esc_diagnostics':
            source=(root/'src/comms/mav_stream.cpp').read_text()
            start=source.index('static uint8_t s_esc_ever_seen = 0;')
            end=source.index('// Per-thruster RPM.', start)
            (Path(d)/'esc_diagnostics.inc').write_text(source[start:end])
            start=source.index('static PackedNames s_packed;')
            pack=source[start:source.index('static void sendPilotSource(',start)]
            start=source.index('static void sendEscReplyRate(')
            (Path(d)/'esc_reply_rates.inc').write_text(pack+source[start:source.index('void update(',start)])
            assert 'sendEscReplyRate(s, iv_nvf);' in source[source.index('void update(',start):]
        if name=='leak_report':
            source=(root/'src/comms/mav_stream.cpp').read_text()
            start=source.index('        // LEAK also rides SYS_STATUS')
            (Path(d)/'leak_report.inc').write_text(source[start:source.index('        // Suppressed when the baro',start)])
            start=source.index('    const uint32_t ext_present =')
            (Path(d)/'leak_bits.inc').write_text(source[start:source.index('    // EXTENSION_USED belongs',start)])
        if name=='pico_stall':
            source=(root/'src/pico/main.cpp').read_text()
            start=source.index('static const int16_t  RPM_FAULT_RPM')
            end=source.index('\n', source.index('static const uint32_t RPM_FAULT_MS', start))
            (Path(d)/'pico_stall_constants.inc').write_text(source[start:end])
            start=source.index('            // fault: PRESENT but commanded to spin and effectively stopped.')
            end=source.index('\n            }\n        }', start) + len('\n            }')
            (Path(d)/'pico_stall_logic.inc').write_text(source[start:end])
        if name=='download_telemetry':
            source=(root/'src/comms/mav_stream.cpp').read_text()
            start=source.index('    if (mav_commands::paramDownloadActive()) {')
            end=source.index('    if (iv_imu && now - t_imu >= iv_imu)',start)
            (Path(d)/'download_telemetry_block.inc').write_text(source[start:end])
        if name=='heal_gate':
            source=(root/'src/drivers/bno085.cpp').read_text()
            start=source.index('    {\n        uint32_t now_ms = millis();')
            end=source.index('    // A single SHTP packet can carry',start)
            (Path(d)/'heal_gate_block.inc').write_text(source[start:end])
        if name=='analog_cadence':
            source=(root/'src/tasks/task_sensor_read.cpp').read_text()
            marker='        // --- Battery / discrete, by clock time (see ANLG_PERIOD_MS) ---'
            if marker not in source: marker='        // --- Battery / discrete decimated ---'   # older checkouts
            start=source.index(marker)
            end=source.index('        // --- Apply calibration (sensor frame) ---',start)
            (Path(d)/'analog_cadence_block.inc').write_text(source[start:end])
        if name=='flare_order':
            source=(root/'src/comms/mav_commands.cpp').read_text()
            start=source.index('        case MAV_CMD_SROT_FLARE_ORDER:')
            end=source.index('        case MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN:',start)
            (Path(d)/'flare_command.inc').write_text(source[start:end])
        cmd=['g++','-std=c++17','-O0','-g','-Wno-address-of-packed-member',
             '-include','initializer_list', '-I'+d, '-I'+str(HERE/'shim'),
             '-I'+str(root/'include'), '-I'+str(root/'src'),
             '-I'+str(root/'shared'), '-I'+str(root/'lib/mavlink'),
             str(HERE/'fixtures'/f'{name}.cpp')]
        if name in ('icm_control', 'icm_turns', 'auto_turn', 'icm_worker', 'icm_output_isolated', 'depth_rate_aid', 'depth_estimator',
                    'arming_icm_control', 'arming_icm_arati', 'arming_icm_isolated', 'persistence_icm',
                    'authority_icm', 'autotune_icm'):
            cmd[1:1] = ['-DSROT_ICM42605', '-DSROT_ICM_CONTROL',
                        '-DSROT_ICM_ROLL_DEG=0', '-DSROT_ICM_PITCH_DEG=0', '-DSROT_ICM_YAW_DEG=0']
        if name in ('icm_output_isolated', 'arming_icm_isolated'):
            cmd.insert(1, '-DSROT_ICM_OUTPUT_ISOLATED')
        if name == 'arming_icm_arati':
            cmd.insert(1, '-DSROT_ICM_ARATI_MOUNT')
        if name == 'autotune_icm':
            cmd[-1] = str(HERE/'fixtures'/'autotune.cpp')
        if name == 'icm_control':
            cmd.insert(1, '-DSROT_ICM_VIBRATION_LOG')
        if name == 'arming_rmt':
            cmd[-1] = str(HERE/'fixtures'/'arming.cpp')
            cmd.insert(1, '-DTHRUSTER_BACKEND=0')
        if name in ('arming_icm_bench', 'arming_icm_control', 'arming_icm_arati', 'arming_icm_isolated'):
            cmd[-1] = str(HERE/'fixtures'/'arming.cpp')
        if name == 'arming_icm_bench':
            cmd.insert(1, '-DSROT_ICM42605')
        if name in ('imu_freshness', 'message_requests_fused'):
            cmd.insert(1, '-DSROT_FUSED_DISTANCE=1')
        if name == 'message_requests_fused':
            cmd[-1] = str(HERE/'fixtures'/'message_requests.cpp')
        if name == 'persistence_icm':
            cmd[-1] = str(HERE/'fixtures'/'persistence.cpp')
        if name in ('motor_tune', 'motor_tune_arati7'):
            cmd[-1] = str(HERE/'fixtures'/'motor_tune.cpp')
        if name == 'calibration_reports_arati7':
            cmd[-1] = str(HERE/'fixtures'/'calibration_reports.cpp')
        if name in ('authority_arati7', 'authority_icm'):
            cmd[-1] = str(HERE/'fixtures'/'authority.cpp')
        # Legacy fixtures link no allocator and select the legacy build explicitly.
        if name == 'arming_icm_arati':
            cmd.insert(1, '-DSROT_ENABLE_GEOMETRIC_FRAMES=1')
        elif name in ('arati', 'motor_tune_arati7', 'authority_arati7', 'authority_icm',
                    'calibration_reports_arati7'):
            cmd.insert(1, '-DSROT_TEST_GEOMETRIC_DEFAULT=1')
        else:
            cmd.insert(1, '-DSROT_ENABLE_GEOMETRIC_FRAMES=0')
        if name in ('movement_distance', 'movement_fused'):
            cmd[-1] = str(HERE/'fixtures'/'movement.cpp')
            cmd.insert(1, '-DSROT_DISTANCE_CONTROL')
        if name == 'movement_fused':
            cmd.insert(1, '-DSROT_FUSED_DISTANCE')
        cmd += [str(root/'src'/m) for m in modules] + ['-o',str(binary)]
        build=subprocess.run(cmd,text=True,capture_output=True)
        if build.returncode:
            print(build.stderr); failed.append(name); continue
        run=subprocess.run([str(binary)],text=True,capture_output=True)
        print(run.stdout,end='')
        if run.returncode:
            print(name+': FAIL '+run.stderr); failed.append(name)
        else:
            print(name+': PASS')
        if name=='second_board' and run.returncode==0:
            boot=subprocess.run([str(binary),'initial-fault'],text=True,capture_output=True)
            print(boot.stdout,end='')
            if boot.returncode:
                print(name+': initial-fault FAIL '+boot.stderr); failed.append(name)
            inverse_cmd=cmd.copy()
            inverse_cmd.insert(1, '-DSECOND_KILL_ACTIVE_LOW=1')
            inverse_build=subprocess.run(inverse_cmd,text=True,capture_output=True)
            if inverse_build.returncode:
                print(inverse_build.stderr); failed.append(name+'-active-low')
            else:
                for extra in ([], ['initial-fault']):
                    inverse=subprocess.run([str(binary)]+extra,text=True,capture_output=True)
                    if inverse.returncode:
                        print(name+': active-low FAIL '+inverse.stderr)
                        failed.append(name+'-active-low')
                if name+'-active-low' not in failed:
                    print(name+': active-low normal/initial-fault PASS')
sys.exit(bool(failed))
