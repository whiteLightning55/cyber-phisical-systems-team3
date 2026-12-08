import re
import time

from MFRC522 import MFRC522


# --------------------------------------------------
# CONFIGURATION
# --------------------------------------------------

BUS = 12
DEV = 0
RST_PIN = None

SPI_SPEED = 1_000_000
KEY_A = [0xFF] * 6

BLOCKS_PER_SECTOR = 4
TOTAL_SECTORS_1K = 16
TOTAL_BLOCKS_1K = 64

MAX_TEXT_LEN = 16
CARD_TIMEOUT = 30

RESELECT_ATTEMPTS = 2
RESELECT_TIMEOUT = 0.15
READ_RETRIES = 1

reader = MFRC522(
    bus=BUS,
    dev=DEV,
    rst_pin=RST_PIN,
    spd=SPI_SPEED,
)


# --------------------------------------------------
# HELPERS
# --------------------------------------------------

def uid_to_string(uid):
    return ":".join(f"{byte:02X}" for byte in uid[:4])


def is_valid_block(block):
    return isinstance(block, int) and 0 <= block < TOTAL_BLOCKS_1K


def is_trailer_block(block):
    return block % BLOCKS_PER_SECTOR == BLOCKS_PER_SECTOR - 1


def is_writable_data_block(block):
    return (
        is_valid_block(block)
        and block != 0
        and not is_trailer_block(block)
    )


def get_sector(block):
    return block // BLOCKS_PER_SECTOR


def authenticate_block(uid, block, quiet=False):
    if not is_valid_block(block):
        if not quiet:
            print("Invalid block number. Use 0-63.")
        return False

    status = reader.MFRC522_Auth(
        reader.PICC_AUTHENT1A,
        block,
        KEY_A,
        uid[:4],
    )

    if status != reader.MI_OK:
        if not quiet:
            print(f"Authentication failed for block {block}.")
            print(
                "Check the card type, Key A, and sector access conditions."
            )
        return False

    return True


def select_card(timeout=CARD_TIMEOUT, quiet=False):
    """Detect and select a card. Return its UID response or None."""
    if not quiet:
        print(f"Present a card (waiting up to {timeout} seconds)...")

    start = time.monotonic()

    while time.monotonic() - start < timeout:
        status, _atqa = reader.MFRC522_Request(reader.PICC_REQALL)

        if status == reader.MI_OK:
            status, uid = reader.MFRC522_Anticoll1()

            if status == reader.MI_OK and len(uid) >= 5:
                sak = reader.MFRC522_PcdSelect1(uid)

                if sak:
                    if not quiet:
                        print(f"Card detected. UID: {uid_to_string(uid)}")
                    return uid

        time.sleep(0.02)

    if not quiet:
        print("No supported card detected before timeout.")

    return None


def wait_for_card(timeout=CARD_TIMEOUT):
    return select_card(timeout=timeout, quiet=False)


def reselect_card(expected_uid):
    """Reselect the card, accepting only the expected UID."""
    for _ in range(RESELECT_ATTEMPTS):
        reader.MFRC522_StopCrypto1()

        uid = select_card(
            timeout=RESELECT_TIMEOUT,
            quiet=True,
        )

        if uid is not None and uid[:4] == expected_uid[:4]:
            return uid

    return None


def decode_value_block(data, block):
    """Decode only a valid MIFARE Classic value-block representation."""
    if len(data) != 16:
        return None

    value_bytes = bytes(data[0:4])
    complement = bytes(data[4:8])
    repeated_value = bytes(data[8:12])
    address_bytes = data[12:16]

    expected_complement = bytes(byte ^ 0xFF for byte in value_bytes)
    address = block & 0xFF
    inverse_address = address ^ 0xFF

    if complement != expected_complement:
        return None

    if repeated_value != value_bytes:
        return None

    if address_bytes != [
        address,
        inverse_address,
        address,
        inverse_address,
    ]:
        return None

    return int.from_bytes(value_bytes, byteorder="little", signed=True)


def print_block(block, data):
    """Print raw bytes; skip decoding for empty data blocks."""
    hex_data = " ".join(f"{byte:02X}" for byte in data)
    print(f"Block {block:02d}: {hex_data}", flush=True)

    if is_trailer_block(block):
        print(
            "           Sector trailer: Key A is masked on read; "
            "remaining bytes contain access bits and Key B.",
            flush=True,
        )
        return

    # Keep the raw bytes visible, but don't decode an all-zero block.
    if len(data) == 16 and all(byte == 0 for byte in data):
        return

    number = decode_value_block(data, block)

    if number is not None:
        print(f"           Number: {number}", flush=True)
        return

    content = bytes(data).split(b"\x00", 1)[0]

    if not content:
        return

    try:
        text = content.decode("utf-8", errors="strict")
    except UnicodeDecodeError:
        print("           Text: <binary data>", flush=True)
        return

    if all(char.isprintable() or char in "\r\n\t" for char in text):
        print(f"           Text: {text!r}", flush=True)
    else:
        print("           Text: <binary data>", flush=True)


def make_value_block(value, block):
    if not -(2**31) <= value < 2**31:
        raise ValueError("Number must fit in a signed 32-bit integer.")

    value_bytes = value.to_bytes(4, byteorder="little", signed=True)
    complement = bytes(byte ^ 0xFF for byte in value_bytes)

    address = block & 0xFF
    inverse_address = address ^ 0xFF

    return list(
        value_bytes
        + complement
        + value_bytes
        + bytes([
            address,
            inverse_address,
            address,
            inverse_address,
        ])
    )


# --------------------------------------------------
# READ AND WRITE OPERATIONS
# --------------------------------------------------

def read_block(uid, block, quiet=False):
    """Authenticate and read one block, returning 16 bytes or None."""
    if not is_valid_block(block):
        if not quiet:
            print("Invalid block number. Use 0-63.")
        return None

    try:
        if not authenticate_block(uid, block, quiet=quiet):
            return None

        status, data = reader.MFRC522_Read(block)

        if status != reader.MI_OK or len(data) != 16:
            if not quiet:
                print(f"Failed to read block {block}.")
            return None

        return list(data)

    finally:
        reader.MFRC522_StopCrypto1()


def read_block_with_retry(uid, block):
    """
    Read a block and, if needed, reselect the card before retrying.
    Each retry gets a fresh card selection and authentication attempt.
    """
    data = read_block(uid, block, quiet=True)

    if data is not None:
        return data

    for _ in range(READ_RETRIES):
        selected_uid = reselect_card(uid)

        if selected_uid is None:
            continue

        data = read_block(selected_uid, block, quiet=True)

        if data is not None:
            return data

    return None


def write_block(uid, block, data):
    """Write exactly 16 bytes; never write block 0 or a trailer."""
    if not is_writable_data_block(block):
        print(
            f"Refusing to write block {block}. "
            "Block 0 and sector trailers are protected."
        )
        return False

    if len(data) != 16:
        print("Data must be exactly 16 bytes.")
        return False

    try:
        if not authenticate_block(uid, block):
            return False

        status = reader.MFRC522_Write(block, data)

        if status != reader.MI_OK:
            print(f"Write failed for block {block}.")
            return False

        print(f"Successfully wrote block {block}.")
        return True

    finally:
        reader.MFRC522_StopCrypto1()


def verify_write(uid, block, expected_data):
    if reselect_card(uid) is None:
        print("Could not reselect the same card for verification.")
        return False

    actual = read_block(uid, block, quiet=True)

    if actual == list(expected_data):
        print("Verification successful.")
        print_block(block, actual)
        return True

    print("Verification failed. The read-back data differs.")
    return False


# --------------------------------------------------
# COMMANDS
# --------------------------------------------------

def command_version():
    version = reader.get_version()
    print(f"RC522 VersionReg: 0x{version:02X}")

    if version == 0xB2:
        print(
            "Reader responds. Version is consistent with an "
            "FM17522-compatible clone."
        )
    elif version in (0x91, 0x92):
        print("Reader responds. Version is consistent with an MFRC522.")
    elif version in (0x00, 0xFF):
        print("Unexpected response. Check SPI wiring, power, and chip select.")
    else:
        print("Reader responds, but this version value is not recognized.")


def command_uid():
    uid = wait_for_card()

    if uid is not None:
        print(f"UID: {uid_to_string(uid)}")


def command_read_block(block):
    uid = wait_for_card()

    if uid is None:
        return

    data = read_block_with_retry(uid, block)

    if data is not None:
        print_block(block, data)
    else:
        print(f"Block {block:02d}: read failed after retry.")


def read_blocks(uid, blocks, title):
    """Print each block's final result immediately, in block order."""
    print(f"\n{title}", flush=True)

    results = {}

    for block in blocks:
        data = read_block_with_retry(uid, block)
        results[block] = data

        if data is None:
            print(
                f"Block {block:02d}: read failed after retry.",
                flush=True,
            )
        else:
            print_block(block, data)

    return results


def command_read_sector(sector):
    if not 0 <= sector < TOTAL_SECTORS_1K:
        print("Invalid sector number. Use 0-15.")
        return

    uid = wait_for_card()

    if uid is None:
        return

    first_block = sector * BLOCKS_PER_SECTOR
    blocks = range(first_block, first_block + BLOCKS_PER_SECTOR)

    read_blocks(
        uid,
        blocks,
        f"Reading sector {sector} (all four blocks, including trailer):",
    )


def command_scan(start_sector=0, end_sector=TOTAL_SECTORS_1K - 1):
    if not (0 <= start_sector <= end_sector < TOTAL_SECTORS_1K):
        print("Sector range must be within 0-15, with start <= end.")
        return

    uid = wait_for_card()

    if uid is None:
        return

    print(
        f"\nScanning sectors {start_sector}-{end_sector} "
        f"on card {uid_to_string(uid)}",
        flush=True,
    )

    failed_blocks = []

    for sector in range(start_sector, end_sector + 1):
        first_block = sector * BLOCKS_PER_SECTOR
        blocks = range(first_block, first_block + BLOCKS_PER_SECTOR)

        results = read_blocks(uid, blocks, f"--- Sector {sector} ---")

        failed_blocks.extend(
            block for block, data in results.items() if data is None
        )

    print("\nScan complete.", flush=True)

    if failed_blocks:
        failed_text = ", ".join(str(block) for block in sorted(set(failed_blocks)))
        print(f"Blocks that could not be read: {failed_text}", flush=True)
    else:
        print("All requested blocks were read successfully.", flush=True)


def command_write_number(value, block):
    if not is_writable_data_block(block):
        print("Cannot write to block 0 or a sector trailer.")
        return

    uid = wait_for_card()

    if uid is None:
        return

    try:
        data = make_value_block(value, block)
    except ValueError as exc:
        print(exc)
        return

    print(f"Writing value {value} to block {block}...")

    if write_block(uid, block, data):
        verify_write(uid, block, data)


def command_write_text(message, block):
    if not is_writable_data_block(block):
        print("Cannot write to block 0 or a sector trailer.")
        return

    try:
        encoded = message.encode("utf-8")
    except UnicodeEncodeError:
        print("The text could not be encoded as UTF-8.")
        return

    if len(encoded) > MAX_TEXT_LEN:
        print(
            f"Text is {len(encoded)} bytes long. "
            f"A single block holds at most {MAX_TEXT_LEN} bytes."
        )
        return

    data = list(encoded.ljust(MAX_TEXT_LEN, b"\x00"))

    uid = wait_for_card()

    if uid is None:
        return

    print(f'Writing text "{message}" to block {block}...')

    if write_block(uid, block, data):
        verify_write(uid, block, data)


def command_erase_block(block):
    """Erase a data block by writing sixteen zeros and verifying them."""
    if not is_writable_data_block(block):
        print(
            f"Cannot erase block {block}. "
            "Block 0 and sector trailers are protected."
        )
        return

    uid = wait_for_card()

    if uid is None:
        return

    zero_data = [0x00] * 16

    print(f"Erasing block {block}...")

    if write_block(uid, block, zero_data):
        verify_write(uid, block, zero_data)


# --------------------------------------------------
# CLI
# --------------------------------------------------

HELP_TEXT = """
Available commands:

  version
      Read the RC522 VersionReg.

  uid
      Detect a card and print its UID.

  scan
      Read all blocks in all 16 sectors, printing results in real time.

  scan <start_sector> <end_sector>
      Scan an inclusive sector range, for example: scan 0 3

  read block <block_number>
      Read one block, including a sector trailer if requested.

  read sector <sector_number>
      Read all four blocks of a sector, including its trailer.

  write <number> in block <block_number>
      Write a MIFARE value-block representation, for example:
      write 432 in block 24

  write text "<message>" in block <block_number>
      Write UTF-8 text to one block, for example:
      write text "Hello World" in block 40

  erase block <block_number>
      Write sixteen zero bytes to a data block and verify the result.
      Example: erase block 16

  help
      Display this help.

  exit
      Quit the program.

Notes:
  - Assumes a MIFARE Classic 1K-compatible card with a four-byte UID.
  - Uses default Key A: FF FF FF FF FF FF.
  - Block 0 and sector trailers are never written.
  - Key A is masked when a sector trailer is read.
  - Each block stores 16 bytes.
  - Empty data blocks are printed without a Text or Number decoding line.
"""


def execute_command(command):
    command = command.strip()

    if not command:
        return True

    if command.lower() in ("exit", "quit"):
        return False

    if command.lower() in ("help", "?"):
        print(HELP_TEXT)
        return True

    if command.lower() == "version":
        command_version()
        return True

    if command.lower() == "uid":
        command_uid()
        return True

    if command.lower() == "scan":
        command_scan()
        return True

    match = re.fullmatch(
        r"scan\s+(\d+)\s+(\d+)",
        command,
        re.IGNORECASE,
    )
    if match:
        command_scan(int(match.group(1)), int(match.group(2)))
        return True

    match = re.fullmatch(
        r"read\s+block\s+(\d+)",
        command,
        re.IGNORECASE,
    )
    if match:
        command_read_block(int(match.group(1)))
        return True

    match = re.fullmatch(
        r"read\s+sector\s+(\d+)",
        command,
        re.IGNORECASE,
    )
    if match:
        command_read_sector(int(match.group(1)))
        return True

    match = re.fullmatch(
        r"write\s+(-?\d+)\s+in\s+block\s+(\d+)",
        command,
        re.IGNORECASE,
    )
    if match:
        command_write_number(
            int(match.group(1)),
            int(match.group(2)),
        )
        return True

    match = re.fullmatch(
        r'write\s+text\s+"(.*)"\s+in\s+block\s+(\d+)',
        command,
        re.IGNORECASE,
    )
    if match:
        command_write_text(
            match.group(1),
            int(match.group(2)),
        )
        return True

    match = re.fullmatch(
        r"erase\s+block\s+(\d+)",
        command,
        re.IGNORECASE,
    )
    if match:
        command_erase_block(int(match.group(1)))
        return True

    print("Unrecognized command. Type 'help' to see available commands.")
    return True


def main():
    print("RUBIK Pi 3 - RC522 RFID CLI")
    print("Type 'help' for commands or 'exit' to quit.\n")

    try:
        command_version()

        while True:
            try:
                command = input("\nRFID> ")
            except EOFError:
                break

            try:
                if not execute_command(command):
                    break
            except KeyboardInterrupt:
                print("\nCommand interrupted.")
            except Exception as exc:
                print(f"Error: {exc}")

    except KeyboardInterrupt:
        print("\nExiting.")
    finally:
        reader.MFRC522_StopCrypto1()
        reader.close()
        print("Reader closed.")


if __name__ == "__main__":
    main()
