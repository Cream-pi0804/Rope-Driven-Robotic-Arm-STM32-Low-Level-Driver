#ifndef __JOINT_H
#define __JOINT_H

uint8_t CalcCRCByte(uint8_t u8Byte, uint8_t u8CRC);
uint8_t CalcCRC(uint8_t *Array,uint16_t Length);
int16_t float_to_int16(float angle);
int joint_init(int joint_id);
void joint_move(int joint_id,int16_t value);
void joint_position_search(int joint_id);
void joint_homing(int joint_id);
void joint_target(int joint_id,int16_t value);
#endif
