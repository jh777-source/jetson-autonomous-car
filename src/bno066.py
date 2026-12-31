# bno055.py
# Jetson Orin Nano + BNO055 I2C driver
# Automatically checks I2C buses 0..10 and addresses 0x28 / 0x29.

import time

try:
    from smbus2 import SMBus
except ImportError:
    try:
        from smbus import SMBus
    except ImportError as exc:
        raise ImportError(
            "I2C 라이브러리가 없습니다. 터미널에서 "
            "'sudo apt install -y python3-smbus i2c-tools' 를 실행하세요."
        ) from exc


class BNO055:
    CHIP_ID_ADDR = 0x00
    CHIP_ID_VALUE = 0xA0
    PAGE_ID_ADDR = 0x07
    UNIT_SEL_ADDR = 0x3B
    OPR_MODE_ADDR = 0x3D
    SYS_TRIGGER_ADDR = 0x3F
    EULER_H_LSB = 0x1A
    MODE_CONFIG = 0x00
    MODE_NDOF = 0x0C

    def __init__(self, bus=None, addr=None):
        self.bus_num, self.addr = self._find_sensor(bus, addr)
        self.bus = SMBus(self.bus_num)

        chip_id = self.bus.read_byte_data(self.addr, self.CHIP_ID_ADDR)
        if chip_id != self.CHIP_ID_VALUE:
            self.bus.close()
            raise RuntimeError(
                f"BNO055 칩 ID가 다릅니다: 0x{chip_id:02X} "
                f"(기대값 0xA0), bus={self.bus_num}, addr=0x{self.addr:02X}"
            )

        # Enter config mode, select page 0, use degrees, then NDOF mode.
        self.bus.write_byte_data(self.addr, self.OPR_MODE_ADDR, self.MODE_CONFIG)
        time.sleep(0.025)
        self.bus.write_byte_data(self.addr, self.PAGE_ID_ADDR, 0x00)
        self.bus.write_byte_data(self.addr, self.UNIT_SEL_ADDR, 0x00)
        time.sleep(0.01)
        self.bus.write_byte_data(self.addr, self.OPR_MODE_ADDR, self.MODE_NDOF)
        time.sleep(1.0)

    @staticmethod
    def _find_sensor(bus, addr):
        buses = [bus] if bus is not None else list(range(0, 11))
        addresses = [addr] if addr is not None else [0x28, 0x29]

        for bus_num in buses:
            try:
                test_bus = SMBus(bus_num)
            except Exception:
                continue
            try:
                for address in addresses:
                    try:
                        chip_id = test_bus.read_byte_data(address, 0x00)
                        if chip_id == 0xA0:
                            test_bus.close()
                            print(
                                f"BNO055 감지: I2C bus {bus_num}, "
                                f"주소 0x{address:02X}"
                            )
                            return bus_num, address
                    except Exception:
                        pass
            finally:
                try:
                    test_bus.close()
                except Exception:
                    pass

        raise RuntimeError(
            "BNO055를 찾지 못했습니다. 전원/배선(SDA, SCL, GND)을 확인하고 "
            "'i2cdetect -y <버스번호>'로 0x28 또는 0x29가 보이는지 확인하세요."
        )

    def read_euler(self):
        # Heading, roll, pitch are signed 16-bit values in 1/16 degree.
        data = self.bus.read_i2c_block_data(self.addr, self.EULER_H_LSB, 6)
        values = []
        for i in (0, 2, 4):
            raw = data[i] | (data[i + 1] << 8)
            if raw >= 0x8000:
                raw -= 0x10000
            values.append(raw / 16.0)
        return tuple(values)  # heading, roll, pitch

    @property
    def euler(self):
        return self.read_euler()

    def close(self):
        self.bus.close()
