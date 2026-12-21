// CAN ids, periods and default model parameters.
// See docs/SIMULATOR_PLAN.md sections 5 and 6.
#pragma once

#include <stdint.h>

// --- CAN bus ---------------------------------------------------------------
constexpr uint32_t CAN_BITRATE = 500000;

// Frames received from the Zombie
constexpr uint32_t ID_LEAF_TORQUE_CMD = 0x1D4; // torque request, HV status
constexpr uint32_t ID_LEAF_VCM_GEAR   = 0x11A; // gear and on/off, telemetry only
constexpr uint32_t ID_LEAF_VCM_ALIVE  = 0x50B; // presence only

// Frames transmitted by the simulator as the inverter
constexpr uint32_t ID_LEAF_INV_STATUS = 0x1DA; // voltage, speed, error
constexpr uint32_t ID_LEAF_INV_TEMPS  = 0x55A; // motor and inverter temperature

// Simulator telemetry frames
constexpr uint32_t ID_SIM_FAST   = 0x4B0; // 10 ms
constexpr uint32_t ID_SIM_SLOW   = 0x4B1; // 100 ms
constexpr uint32_t ID_SIM_EVENT  = 0x4B2; // on event

// --- Timing ----------------------------------------------------------------
constexpr uint32_t TICK_MS            = 10;  // simulation tick, 0x1DA period
constexpr uint32_t SLOW_PERIOD_TICKS  = 10;  // 0x55A and 0x4B1 every 100 ms
constexpr uint32_t SUBSTEPS_PER_TICK  = 10;  // 1 ms model sub-steps
constexpr uint32_t RX_TIMEOUT_MS      = 100; // no valid 0x1D4 -> zero torque
constexpr uint32_t TICK_TOLERANCE_US  = 500; // target 10 ms +/- 0.5 ms
constexpr uint32_t JITTER_WINDOW_TICKS = 100; // worst jitter per second

// --- Tasks -----------------------------------------------------------------
// The tick has core 1 to itself; CAN receive and the console run on core 0.
// can_rx_task takes the TWAI driver lock (twai_read_alerts), which the TWAI
// ISR holds through its errata reset on every bus error; on core 1 that held
// off the tick by about 0.6 ms (M5 bench).
constexpr int SIM_TASK_CORE      = 1;
constexpr int SIM_TASK_PRIO      = 24; // configMAX_PRIORITIES - 1
constexpr int CAN_RX_TASK_CORE   = 0;
constexpr int CAN_RX_TASK_PRIO   = 23;
constexpr int CONSOLE_TASK_CORE  = 0;
constexpr int CONSOLE_TASK_PRIO  = 1;
// UART and TWAI drivers are installed from this core so their ISRs stay off
// the tick's core.
constexpr int DRIVER_CORE        = 0;
constexpr int INIT_TASK_PRIO     = 5;
constexpr uint32_t INIT_STACK_BYTES = 6144; // SD mount and NVS read
constexpr uint32_t TASK_STACK_BYTES = 4096;
constexpr uint32_t CONSOLE_STACK_BYTES = 6144; // snapshots and SD buffers

constexpr uint32_t CAN_TX_QUEUE_LEN = 32; // plan: at least 16
constexpr uint32_t CAN_RX_QUEUE_LEN = 32;

// zset and zget wait this long for the Zombie's SDO reply (plan M5a)
constexpr uint32_t ZSDO_TIMEOUT_MS = 100;

// Console bus log (canlog), which replaces SavvyCAN on the bench. Filtered
// mode keeps what the tools need: the Zombie's torque request, gear and
// governor frames, the simulator's own frames, and SDO to and from node 3.
constexpr uint32_t CANLOG_QUEUE_LEN = 256;  // frames; about 0.5 s at filtered rate
constexpr uint32_t CANLOG_IDS[] = {0x11A, 0x1D4, 0x1DA, 0x4A0, 0x4A1, 0x4A2, 0x4A3, 0x4A4,
                                   0x4A5, 0x4B0, 0x4B1, 0x4B2, 0x4B3, 0x55A, 0x583, 0x603};

// --- Console, streaming, files -----------------------------------------------
constexpr uint32_t SIM_CMD_QUEUE_LEN   = 8;    // console -> tick commands
constexpr uint32_t STREAM_RING_LEN     = 256;  // samples, power of two
constexpr uint32_t STATUS_WINDOW_MS    = 1000; // "in the last second" (LED, flags)
constexpr uint32_t PRESET_JSON_MAX     = 1024; // bytes
constexpr const char *SD_PROFILE_DIR   = "/profiles/";
constexpr const char *SD_PRESET_DIR    = "/presets/";
constexpr uint8_t  LED_LEVEL           = 24;   // WS2812 brightness, 0-255
constexpr uint32_t SPEED_NOISE_SEED    = 0x5EED1DA1u;
constexpr uint32_t LOAD_NOISE_SEED     = 0x10ADu;

// --- Default model parameters (placeholders until section 9 fits) ---------

// Torque request scale in Nm per 0x1D4 bit. Plan section 12, V1, settled
// 8 Nov 2026 from tractor logs: the inverter's reported torque is 0.249-0.250
// Nm per request bit, and DC power from the shunt agrees at 84-86 % efficiency.
constexpr float K_T_DEFAULT = 0.25f;

// Fill the reported torque in 0x1DA bytes 2-3 with the model's motor torque.
// Plan section 12, V3, settled 8 Nov 2026: the layout tracks the request in
// tractor logs (r = 0.998). The Zombie does not read it; set 0 to send zeros.
#define SIM_REPORT_TORQUE 1

// Plant (plan section 6). Placeholders until the identification runs.
constexpr float J_DEFAULT_KGM2   = 0.30f;  // no-load acceleration run
constexpr float TC_DEFAULT_NM    = 5.0f;   // coast-down
constexpr float B_DEFAULT_NMS    = 0.02f;  // coast-down, Nm·s/rad
constexpr float C_DEFAULT_NMS2   = 0.0f;   // coast-down, Nm·s²/rad²
constexpr float TAU_DEFAULT_MS   = 30.0f;  // request against reported torque in logs
// Plan section 12, V2: settled by Ben, 21 Dec 2026 (280 Nm, 80 kW).
constexpr float TMAX_DEFAULT_NM  = 280.0f;
constexpr float PMAX_DEFAULT_KW  = 80.0f;

constexpr float UDC_DEFAULT_V        = 360.0f; // tractor pack nominal
constexpr float MOTOR_TEMP_DEFAULT_C = 40.0f;
constexpr float INV_TEMP_DEFAULT_C   = 40.0f;

// Reported speed noise (set noise <rpm>). Its shape is fitted from the
// tractor logs of 7 Nov 2026 by tools/fit_noise.py (plan item I6); white
// noise (noise_fc 0) stays the default so old scripts behave as before.
constexpr float NOISE_FC_DEFAULT_HZ = 0.0f;
constexpr float NOISE_BW_DEFAULT_HZ = 4.0f;
