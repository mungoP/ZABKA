/**
 * @file bridge_vectors.h
 * @brief Golden test vectors for zabka/bridge_protocol.h and the CAN packing in
 *        zabka/can_protocol.h, as lowercase hex strings.
 *
 * Shared by the C host tests (firmware/esp32_bridge/test/) and the Python
 * tests (software/bridge/tests/), so both ends of the serial link are checked
 * against the same bytes. The Python test parses the `#define ZBV_<NAME> "..."`
 * lines with a regex: keep one define per line.
 *
 * Frames are complete wire frames, delimiters included. The inputs that
 * produced each one are listed in its comment and rebuilt by both test suites.
 */
#ifndef ZABKA_BRIDGE_VECTORS_H
#define ZABKA_BRIDGE_VECTORS_H

/* COMMAND {p_des 0.5, v_des -2.0, kp 40, kd 1.0, t_ff 3.0} */
#define ZBV_CAN_COMMAND "851e7c1148333955"
/* STATE {position -1.0, velocity 4.0, current -5.0, fault 0, 35 C, ARMED, flags configured|calibrated|zeroed} */
#define ZBV_CAN_STATE "75c287e700004b72"
/* PING, seq 0 */
#define ZBV_PING "000201033e2e00"
/* ARM, seq 7, key 0xA5 */
#define ZBV_ARM "00060407a5846c00"
/* TARGETS, seq 200, mask 0x0203, slot k = COMMAND {0.1 * k, 0, 20, 0.5, 0} */
#define ZBV_TARGETS "000602c8030280028004a419a80481068004a419a804820c8004a419a80483128004a419a80484188004a419a804851e8004a419a80486248004a419a804872a8004a419a80488318004a419a80489378004a419a80338db00"
/* ADMIN, seq 1: ZERO to node 3, DLC 4, -0.25 rad */
#define ZBV_ADMIN_ZERO "00060301030304010380be01010103b08400"
/* BRIDGE_ACK, seq 9: answers ARM seq 7, result ESTOP, state STOPPED */
#define ZBV_BRIDGE_ACK "0009830904070401282f00"
/* STATE, seq 42: uptime 123456 ms, RUNNING, reasons BOOT|ESTOP, inputs IMU_OK,
 * TEC 1, REC 2, bus-off 3, lost 4, fresh 0x0001, age {0, 255 x 9},
 * slot 0 = the CAN_STATE payload above, others zero, gyro {0.5, -0.25, 1.0},
 * accel {0, 0, 9.81}, average cell 3950 mV, pack 4740 (47.40 V) */
#define ZBV_STATE "0006812a40e20103020307040102030401010effffffffffffffffff75c287e701034b720101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101023f010380be0103803f010101010101010bc3f51c416e0f84122e9e00"
/* COBS of the 300 bytes (1 + i % 255), i = 0..299, no delimiters */
#define ZBV_COBS_300 "ff0102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d2e2f303132333435363738393a3b3c3d3e3f404142434445464748494a4b4c4d4e4f505152535455565758595a5b5c5d5e5f606162636465666768696a6b6c6d6e6f707172737475767778797a7b7c7d7e7f808182838485868788898a8b8c8d8e8f909192939495969798999a9b9c9d9e9fa0a1a2a3a4a5a6a7a8a9aaabacadaeafb0b1b2b3b4b5b6b7b8b9babbbcbdbebfc0c1c2c3c4c5c6c7c8c9cacbcccdcecfd0d1d2d3d4d5d6d7d8d9dadbdcdddedfe0e1e2e3e4e5e6e7e8e9eaebecedeeeff0f1f2f3f4f5f6f7f8f9fafbfcfdfe2fff0102030405060708090a0b0c0d0e0f101112131415161718191a1b1c1d1e1f202122232425262728292a2b2c2d"

#endif /* ZABKA_BRIDGE_VECTORS_H */
