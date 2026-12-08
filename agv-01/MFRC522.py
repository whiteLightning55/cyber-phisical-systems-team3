import time
import spidev


class MFRC522:
    MI_OK = 0
    MI_NOTAGERR = 1
    MI_ERR = 2

    PCD_IDLE = 0x00
    PCD_CALCCRC = 0x03
    PCD_AUTHENT = 0x0E
    PCD_TRANSCEIVE = 0x0C
    PCD_SOFTRESET = 0x0F

    PICC_REQIDL = 0x26
    PICC_REQALL = 0x52
    PICC_ANTICOLL1 = 0x93
    PICC_SELECTTAG = 0x93
    PICC_AUTHENT1A = 0x60
    PICC_AUTHENT1B = 0x61
    PICC_READ = 0x30
    PICC_WRITE = 0xA0
    PICC_HALT = 0x50

    CommandReg = 0x01
    CommIEnReg = 0x02
    DivIEnReg = 0x03
    CommIrqReg = 0x04
    DivIrqReg = 0x05
    ErrorReg = 0x06
    Status2Reg = 0x08
    FIFODataReg = 0x09
    FIFOLevelReg = 0x0A
    ControlReg = 0x0C
    BitFramingReg = 0x0D
    ModeReg = 0x11
    TxControlReg = 0x14
    TxASKReg = 0x15
    CRCResultRegH = 0x21
    CRCResultRegL = 0x22
    TModeReg = 0x2A
    TPrescalerReg = 0x2B
    TReloadRegH = 0x2C
    TReloadRegL = 0x2D
    VersionReg = 0x37

    def __init__(self, bus=12, dev=0, rst_pin=None, spd=100000):
        self.spi = spidev.SpiDev()
        self.spi.open(bus, dev)
        self.spi.max_speed_hz = spd
        self.spi.mode = 0
        self.spi.bits_per_word = 8
        self.rst_pin = rst_pin
        self._init_reader()

    def close(self):
        if self.spi is not None:
            self.spi.close()
            self.spi = None

    # ---------------- Register access ----------------

    def _read_reg(self, reg):
        address = ((reg << 1) & 0x7E) | 0x80
        response = self.spi.xfer2([address, 0x00])
        return response[1]

    def _write_reg(self, reg, value):
        address = (reg << 1) & 0x7E
        self.spi.xfer2([address, value & 0xFF])

    def _set_bits(self, reg, mask):
        self._write_reg(reg, self._read_reg(reg) | mask)

    def _clear_bits(self, reg, mask):
        self._write_reg(reg, self._read_reg(reg) & (~mask & 0xFF))

    def _reset_fifo(self):
        self._write_reg(self.FIFOLevelReg, 0x80)

    def _write_fifo(self, data):
        for value in data:
            self._write_reg(self.FIFODataReg, value)

    def _read_fifo(self, count):
        if count <= 0:
            return []
        return [self._read_reg(self.FIFODataReg) for _ in range(count)]

    # ---------------- Initialization ----------------

    def _init_reader(self):
        self._write_reg(self.CommandReg, self.PCD_SOFTRESET)
        time.sleep(0.05)

        self._write_reg(self.TModeReg, 0x8D)
        self._write_reg(self.TPrescalerReg, 0x3E)
        self._write_reg(self.TReloadRegL, 30)
        self._write_reg(self.TReloadRegH, 0)
        self._write_reg(self.TxASKReg, 0x40)
        self._write_reg(self.ModeReg, 0x3D)

        self._antenna_on()
        time.sleep(0.05)

    def _antenna_on(self):
        if (self._read_reg(self.TxControlReg) & 0x03) != 0x03:
            self._set_bits(self.TxControlReg, 0x03)

    def get_version(self):
        return self._read_reg(self.VersionReg)

    # ---------------- Transceive ----------------

    def _transceive(self, data, valid_bits=0):
        self._write_reg(self.CommandReg, self.PCD_IDLE)
        self._write_reg(self.CommIrqReg, 0x7F)
        self._reset_fifo()
        self._write_fifo(data)
        self._write_reg(self.BitFramingReg, valid_bits & 0x07)

        self._write_reg(self.CommandReg, self.PCD_TRANSCEIVE)
        self._set_bits(self.BitFramingReg, 0x80)

        start = time.monotonic()
        irq = 0

        while time.monotonic() - start < 0.05:
            irq = self._read_reg(self.CommIrqReg)

            if irq & 0x30:
                break

            if irq & 0x01:
                self._clear_bits(self.BitFramingReg, 0x80)
                return self.MI_NOTAGERR, []

        self._clear_bits(self.BitFramingReg, 0x80)

        if not (irq & 0x30):
            return self.MI_NOTAGERR, []

        error = self._read_reg(self.ErrorReg)
        if error & 0x1B:
            return self.MI_ERR, []

        count = self._read_reg(self.FIFOLevelReg)
        received = self._read_fifo(count)

        return self.MI_OK, received

    # ---------------- CRC ----------------

    def _calculate_crc(self, data):
        self._write_reg(self.CommandReg, self.PCD_IDLE)
        self._write_reg(self.DivIrqReg, 0x04)
        self._reset_fifo()
        self._write_fifo(data)
        self._write_reg(self.CommandReg, self.PCD_CALCCRC)

        start = time.monotonic()

        while time.monotonic() - start < 0.05:
            if self._read_reg(self.DivIrqReg) & 0x04:
                return [
                    self._read_reg(self.CRCResultRegL),
                    self._read_reg(self.CRCResultRegH),
                ]

        return None

    # ---------------- Card request ----------------

    def MFRC522_Request(self, req_mode=PICC_REQALL):
        self._write_reg(self.BitFramingReg, 0x07)
        status, data = self._transceive([req_mode], valid_bits=7)

        if status != self.MI_OK or len(data) != 2:
            return self.MI_NOTAGERR, []

        return self.MI_OK, data

    # ---------------- Anticollision ----------------

    def MFRC522_Anticoll1(self):
        self._write_reg(self.BitFramingReg, 0x00)

        status, data = self._transceive([
            self.PICC_ANTICOLL1,
            0x20,
        ])

        if status != self.MI_OK or len(data) != 5:
            return self.MI_ERR, []

        checksum = data[0] ^ data[1] ^ data[2] ^ data[3]
        if checksum != data[4]:
            return self.MI_ERR, []

        return self.MI_OK, data

    # ---------------- Card selection ----------------

    def MFRC522_PcdSelect1(self, uid):
        if len(uid) < 5:
            return 0

        packet = [self.PICC_SELECTTAG, 0x70] + list(uid[:5])
        crc = self._calculate_crc(packet)

        if crc is None:
            return 0

        packet.extend(crc)
        status, data = self._transceive(packet)

        if status != self.MI_OK or len(data) < 1:
            return 0

        sak = data[0]

        if len(data) >= 3:
            expected_crc = self._calculate_crc([sak])
            if expected_crc is not None and data[1:3] != expected_crc:
                return 0

        return sak

    # ---------------- Halt card ----------------

    def MFRC522_HaltA(self):
        packet = [self.PICC_HALT, 0x00]
        crc = self._calculate_crc(packet)

        if crc is None:
            return self.MI_ERR

        packet.extend(crc)
        status, _data = self._transceive(packet)

        # No response is normal for a successful HALT command.
        if status == self.MI_NOTAGERR:
            return self.MI_OK

        return status

    # ---------------- Authentication ----------------

    def MFRC522_Auth(self, mode, block_addr, key, uid):
        if len(key) != 6 or len(uid) < 4:
            return self.MI_ERR

        data = [mode, block_addr] + list(key) + list(uid[:4])

        self._write_reg(self.CommandReg, self.PCD_IDLE)
        self._write_reg(self.CommIrqReg, 0x7F)
        self._reset_fifo()
        self._write_fifo(data)
        self._write_reg(self.CommandReg, self.PCD_AUTHENT)

        start = time.monotonic()

        while time.monotonic() - start < 0.05:
            irq = self._read_reg(self.CommIrqReg)

            if irq & 0x10:
                break

            if irq & 0x01:
                return self.MI_ERR

        if self._read_reg(self.Status2Reg) & 0x08:
            return self.MI_OK

        return self.MI_ERR

    # ---------------- Read block ----------------

    def MFRC522_Read(self, block_addr):
        """
        Read one 16-byte block after authentication.

        The card response contains 16 data bytes followed
        by two CRC_A bytes. Return only the 16 data bytes.
        """
        packet = [self.PICC_READ, block_addr]
        crc = self._calculate_crc(packet)

        if crc is None:
            return self.MI_ERR, []

        packet.extend(crc)
        status, data = self._transceive(packet)

        if status != self.MI_OK:
            return self.MI_ERR, []

        # A complete MIFARE Classic READ response is 18 bytes.
        if len(data) != 18:
            return self.MI_ERR, []

        block_data = data[:16]
        received_crc = data[16:18]
        expected_crc = self._calculate_crc(block_data)

        if expected_crc is None or received_crc != expected_crc:
            return self.MI_ERR, []

        return self.MI_OK, block_data

    # ---------------- Write block ----------------

    def MFRC522_Write(self, block_addr, data):
        if len(data) != 16:
            return self.MI_ERR

        packet = [self.PICC_WRITE, block_addr]
        crc = self._calculate_crc(packet)

        if crc is None:
            return self.MI_ERR

        packet.extend(crc)
        status, response = self._transceive(packet)

        if (
            status != self.MI_OK
            or not response
            or (response[0] & 0x0F) != 0x0A
        ):
            return self.MI_ERR

        packet = [value & 0xFF for value in data]
        crc = self._calculate_crc(packet)

        if crc is None:
            return self.MI_ERR

        packet.extend(crc)
        status, response = self._transceive(packet)

        if (
            status != self.MI_OK
            or not response
            or (response[0] & 0x0F) != 0x0A
        ):
            return self.MI_ERR

        return self.MI_OK

    # ---------------- Stop Crypto1 ----------------

    def MFRC522_StopCrypto1(self):
        self._clear_bits(self.Status2Reg, 0x08)
