"""
Fixed-width integer conversion utilities.

Provides functions for converting Python integers into signed and unsigned
8-bit, 16-bit, 32-bit, and 64-bit integer representations.

All conversions use two's complement representation and wrap values to the
target bit width, discarding any bits outside that width.

These utilities are useful when working with binary protocols, serialization,
bitwise operations, and fixed-width integer fields.
"""

def to_u8(value: int) -> int:
    return value & 0xFF

def to_i8(value: int) -> int:
    value &= 0xFF
    return value if value < 0x80 else value - 0x100


def to_u16(value: int) -> int:
    return value & 0xFFFF

def to_i16(value: int) -> int:
    value &= 0xFFFF
    return value if value < 0x8000 else value - 0x10000


def to_u32(value: int) -> int:
    return value & 0xFFFFFFFF

def to_i32(value: int) -> int:
    value &= 0xFFFFFFFF
    return value if value < 0x80000000 else value - 0x100000000


def to_u64(value: int) -> int:
    return value & 0xFFFFFFFFFFFFFFFF

def to_i64(value: int) -> int:
    value &= 0xFFFFFFFFFFFFFFFF
    return (
        value
        if value < 0x8000000000000000
        else value - 0x10000000000000000
    )
