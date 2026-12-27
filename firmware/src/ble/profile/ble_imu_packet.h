/* Layout of one "IMU Data" notification. Little-endian, no padding. Must match tools/ble_receiver.py.
 *
 *   offset  size  field
 *   0       2     seq      uint16, sample number of the first sample in this packet (wraps at 65535)
 *   2       4     t_ms     uint32, board time in ms when the first sample was read
 *   6       12*n  n samples, each: ax, ay, az, gx, gy, gz as int16 raw counts
 *                 (accel 8192 counts per g, gyro 65.5 counts per deg/s, same as the M lines)
 *
 * n = (length - 6) / 12, from 1 to BLE_IMU_MAX_SAMPLES_PER_PACKET. Sample k of a packet has
 * seq = seq + k and was read about k * BLE_IMU_SAMPLE_PERIOD_MS after the first.
 * With the default BLE packet size (MTU 23) only 1 sample fits (18 bytes). If the receiver asks for a
 * bigger MTU (phones and PCs usually do), up to 4 samples are packed when the link falls behind. */
#ifndef BLE_IMU_PACKET_H
#define BLE_IMU_PACKET_H

#define BLE_IMU_HEADER_LEN               (6U)
#define BLE_IMU_SAMPLE_LEN               (12U)
#define BLE_IMU_MAX_SAMPLES_PER_PACKET   (4U)
/* IMU Data characteristic size. Since fw dec10-v1 a notification carries 1..5 whole 42-byte tf_packets
 * (src/tf_packet.h) back to back, so the old layout above is unused; 5 x 42 = 210 fits MTU 247. */
#define BLE_IMU_PACKET_MAX_LEN           (210U)

#endif /* BLE_IMU_PACKET_H */
