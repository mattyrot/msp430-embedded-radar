import re

def decode_hex_text(hex_text):
    """
    Decodes a block of 16-bit hexadecimal words into readable ASCII text.

    HOW THE ENCODING WORKS:
    -----------------------
    Each 16-bit value (word) represents two ASCII characters, but stored
    in little-endian byte order. This means the low byte comes first.

    Example:
        0x7374 → bytes are 0x74 ('t') and 0x73 ('s')
               → represents the characters "ts"

    Decoding Steps:
        1. Read each 16-bit hex word (e.g. 0x7374)
        2. Split into two bytes:
             - low_byte = rightmost 8 bits (word & 0xFF)
             - high_byte = leftmost 8 bits ((word >> 8) & 0xFF)
        3. Reverse the byte order (low, then high)
        4. Convert each byte to its ASCII character
        5. Skip non-printable characters (like 0x00 or 0xFFFF terminators)
    """

    # Find all hexadecimal words like 0x7374, 0x6F20, etc.
    hex_values = re.findall(r'0x[0-9A-Fa-f]+', hex_text)

    decoded_chars = []

    for h in hex_values:
        word = int(h, 16)

        # Skip special values or markers (e.g., 0xFFFF)
        if word == 0xFFFF:
            continue

        # Split the 16-bit word into two bytes (handle little-endian)
        low_byte = word & 0xFF
        high_byte = (word >> 8) & 0xFF

        # Convert only printable ASCII characters
        for byte in (low_byte, high_byte):
            if 32 <= byte <= 126 or byte in (9, 10, 13):  # printable or whitespace
                decoded_chars.append(chr(byte))

    # Combine all characters into a single text string
    return ''.join(decoded_chars)


# Example usage:
if __name__ == "__main__":
    data = """
    0x01A5
0x000A	0x0026	0x6373	0x6972	0x7470	0x705F
0x6664	0x3130	0x4130	0x300A	0x3134	0x0A45
0x3230	0x3431	0x300A	0x0A35	0x3630	0x3332
0x300A	0x3131	0x0A34	0x3730	0x3431	0x4333
0x300A	0x0A38

    """

    print(decode_hex_text(data))
