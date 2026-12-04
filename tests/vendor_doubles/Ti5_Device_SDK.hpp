#pragma once
// Compile-only public contract for the standalone tool on non-Linux hosts.
// Never added to production include paths; does not define SDK initialization.
#include <cstdint>
void pair();
void close();
bool motor_paired(std::uint32_t id);
double get_Position(std::uint32_t id);
double get_Min_Position(std::uint32_t id);
double get_Max_Position(std::uint32_t id);
void set_Position(std::uint32_t id,double position);
void Clear_Error(std::uint32_t id);
void Motor_Enable(std::uint32_t id);
std::uint32_t get_Error_Status(std::uint32_t id);
