#!/usr/bin/env python3
"""
CRC32 calculator for binary files with size information.
Usage: python crc32_calculator.py <binary_file>
"""

import sys
import zlib
import os

def calculate_crc32(filename):
    """Calculate CRC32 of a binary file, padded to match STM32 Flash."""
    try:
        with open(filename, 'rb') as f:
            data = f.read()

        # STM32 writes in 16-byte Quad-Words. Pad remainder with 0xFF.
        padding_length = (16 - (len(data) % 16)) % 16
        data += b'\xFF' * padding_length

        # Calculate standard zlib CRC32 over the padded data
        crc = zlib.crc32(data)
        return crc & 0xffffffff
    except Exception as e:
        print(f"Error reading file: {e}", file=sys.stderr)
        return None

def get_file_size(filename):
    """Get file size in bytes."""
    try:
        return os.path.getsize(filename)
    except Exception as e:
        print(f"Error getting file size: {e}", file=sys.stderr)
        return None

if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python crc32_calculator.py <binary_file>")
        sys.exit(1)
    
    binary_file = sys.argv[1]
    
    if not os.path.exists(binary_file):
        print(f"Error: File '{binary_file}' not found", file=sys.stderr)
        sys.exit(1)
    
    crc32_value = calculate_crc32(binary_file)
    size = get_file_size(binary_file)
    
    if crc32_value is not None and size is not None:
        print(f"Binary: {os.path.basename(binary_file)}")
        print(f"Size:   {size} bytes ({size/1024:.2f} KB)")
        print(f"CRC32:  0x{crc32_value:08X}")
        sys.exit(0)
    else:
        sys.exit(1)
