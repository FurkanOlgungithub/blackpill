/**
  * @file           : comm_protocol.h
  * @brief          : Binary Communication Protocol Header (Harmonized with Jetson hw_bridge_node)
  * @author         : Antigravity / AUV Team
  ******************************************************************************
  */

#ifndef __COMM_PROTOCOL_H
#define __COMM_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

#define COMM_HEADER_BYTE1     0xAA
#define COMM_HEADER_BYTE2     0xBB

#define MSG_ID_TELEMETRY      0x01
#define MSG_ID_MOTOR_CMD      0x10

#define RING_BUFFER_SIZE      256

#pragma pack(push, 1)

typedef struct {
    uint8_t header1;     // 0xAA
    uint8_t header2;     // 0xBB
    uint8_t payload_len; // Size of payload in bytes
    uint8_t msg_id;      // Message ID (0x01 or 0x10)
} Comm_Header_t;

typedef struct {
    float imu_ax, imu_ay, imu_az;   // Accel in m/s^2 or g
    float imu_gx, imu_gy, imu_gz;   // Gyro in rad/s or deg/s
    float mag_x, mag_y, mag_z;      // Magnetometer in uT
    float pressure_pascal;          // Pressure in Pascals (mbar * 100)
    float depth_m;                  // Depth in meters
    float water_temp_c;             // Water temperature in °C
    float esc_voltage;              // ESC Battery Voltage (V)
    float esc_current;              // ESC Current (A)
    uint32_t esc_erpm[6];           // ESC eRPM (6 Motors)
    uint8_t esc_temp;               // ESC Temperature (°C)
    uint8_t is_armed;               // Arm state (1/0)
} Telemetry_Payload_t;

typedef struct {
    uint8_t arm_cmd;                // 1 = Armed, 0 = Disarmed
    float thruster_cmds[6];         // Normalized motor commands [-1.0, 1.0]
} MotorCmd_Payload_t;

typedef struct {
    Comm_Header_t header;
    Telemetry_Payload_t payload;
    uint8_t checksum;
} Packet_Telemetry_t;

typedef struct {
    Comm_Header_t header;
    MotorCmd_Payload_t payload;
    uint8_t checksum;
} Packet_MotorCmd_t;

#pragma pack(pop)

typedef struct {
    uint8_t buffer[RING_BUFFER_SIZE];
    uint16_t head;
    uint16_t tail;
} RingBuffer_t;

/**
  * @brief Calculates 8-bit checksum sum over byte buffer.
  */
uint8_t Comm_CalculateChecksum(const uint8_t *data, uint16_t len);

/**
  * @brief Pushes received byte into circular ring buffer.
  */
void Comm_RxRingBuffer_Push(uint8_t data);

/**
  * @brief Parses incoming buffer for valid Motor Command packets.
  * @param motor_cmd Output pointer for parsed MotorCmd_Payload_t
  * @return true if valid packet parsed
  */
bool Comm_ParseIncoming(MotorCmd_Payload_t *motor_cmd);

/**
  * @brief Formats a Telemetry packet into byte buffer ready to send via USB.
  * @param telem Pointer to telemetry data struct
  * @param out_buf Output byte buffer
  * @param out_len Output length pointer
  */
void Comm_BuildTelemetryPacket(const Telemetry_Payload_t *telem, uint8_t *out_buf, uint16_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* __COMM_PROTOCOL_H */
