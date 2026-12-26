#pragma once
// The names that the vector table uses; startup.cpp has them on the chip.
#include <cstdint>

extern "C" {
std::uint32_t _estack;

void _reset() {}

void _default() {}

void _nmi() {}

void _hardfault() {}

void _memmanage() {}

void _busfault() {}

void _usagefault() {}

void _svcall() {}

void _debugmon() {}

void _pendsv() {}

void _systick() {}
}
