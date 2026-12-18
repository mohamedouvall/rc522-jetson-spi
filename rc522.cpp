#include <iostream>
#include <iomanip>
#include <vector>
#include <array>
#include <string>
#include <cstring>
#include <stdexcept>
#include <algorithm>
#include <limits>
#include <cstdint>
#include <sstream>

#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/spi/spidev.h>

class RC522 {
public:
    explicit RC522(const std::string& dev = "/dev/spidev0.0",
                   uint32_t speed = 1000000)
        : device_(dev), speed_(speed) {
        openSpi();
        init();
    }

    ~RC522() {
        if (fd_ >= 0) close(fd_);
    }

    bool readUID(std::vector<uint8_t>& uid) {
        uid.clear();

        writeReg(CommandReg, PCD_Idle);
        writeReg(ComIrqReg, 0x7F);
        writeReg(FIFOLevelReg, 0x80);
        writeReg(FIFODataReg, PICC_REQIDL);
        writeReg(BitFramingReg, 0x07);
        writeReg(CommandReg, PCD_Transceive);
        setBitMask(BitFramingReg, 0x80);

        if (!waitIrq(0x30)) return false;

        uint8_t error = readReg(ErrorReg);
        if (error & 0x1B) return false;

        writeReg(CommandReg, PCD_Idle);
        writeReg(ComIrqReg, 0x7F);
        writeReg(FIFOLevelReg, 0x80);
        writeReg(FIFODataReg, PICC_ANTICOLL);
        writeReg(FIFODataReg, 0x20);
        writeReg(BitFramingReg, 0x00);
        writeReg(CommandReg, PCD_Transceive);
        setBitMask(BitFramingReg, 0x80);

        if (!waitIrq(0x30)) return false;

        error = readReg(ErrorReg);
        if (error & 0x1B) return false;

        uint8_t fifoLevel = readReg(FIFOLevelReg);
        if (fifoLevel < 5) return false;

        std::array<uint8_t, 5> buffer{};
        for (int i = 0; i < 5; ++i) {
            buffer[i] = readReg(FIFODataReg);
        }

        uint8_t check = 0;
        for (int i = 0; i < 4; ++i) check ^= buffer[i];
        if (check != buffer[4]) return false;

        uid.assign(buffer.begin(), buffer.begin() + 4);
        return true;
    }

    bool selectTag(const std::vector<uint8_t>& uid, uint8_t& sak) {
        if (uid.size() != 4) return false;

        std::array<uint8_t, 9> buf{};
        buf[0] = PICC_SELECTTAG;
        buf[1] = 0x70;
        for (int i = 0; i < 4; ++i) buf[2 + i] = uid[i];
        buf[6] = uid[0] ^ uid[1] ^ uid[2] ^ uid[3];

        auto crc = calculateCRC(std::vector<uint8_t>(buf.begin(), buf.begin() + 7));
        buf[7] = crc[0];
        buf[8] = crc[1];

        writeReg(CommandReg, PCD_Idle);
        writeReg(ComIrqReg, 0x7F);
        writeReg(FIFOLevelReg, 0x80);
        for (int i = 0; i < 9; ++i) writeReg(FIFODataReg, buf[i]);
        writeReg(BitFramingReg, 0x00);
        writeReg(CommandReg, PCD_Transceive);
        setBitMask(BitFramingReg, 0x80);

        if (!waitIrq(0x30)) return false;

        uint8_t error = readReg(ErrorReg);
        if (error & 0x1B) return false;

        uint8_t fifoLevel = readReg(FIFOLevelReg);
        if (fifoLevel == 0) return false;

        sak = readReg(FIFODataReg);
        return true;
    }

    bool authA(uint8_t blockAddr,
               const std::array<uint8_t, 6>& key,
               const std::vector<uint8_t>& uid) {
        if (uid.size() < 4) return false;

        writeReg(CommandReg, PCD_Idle);
        writeReg(ComIrqReg, 0x7F);
        writeReg(FIFOLevelReg, 0x80);

        writeReg(FIFODataReg, PICC_AUTHENT1A);
        writeReg(FIFODataReg, blockAddr);
        for (uint8_t b : key) writeReg(FIFODataReg, b);
        for (int i = 0; i < 4; ++i) writeReg(FIFODataReg, uid[i]);

        writeReg(CommandReg, PCD_MFAuthent);

        if (!waitIrq(0x10)) return false;

        uint8_t error = readReg(ErrorReg);
        if (error & 0x1B) return false;

        uint8_t status2 = readReg(Status2Reg);
        return (status2 & 0x08);
    }

    void stopCrypto() {
        clearBitMask(Status2Reg, 0x08);
    }

    bool haltCard() {
        std::array<uint8_t, 4> cmd{};
        cmd[0] = 0x50;
        cmd[1] = 0x00;
        auto crc = calculateCRC(std::vector<uint8_t>(cmd.begin(), cmd.begin() + 2));
        cmd[2] = crc[0];
        cmd[3] = crc[1];

        writeReg(CommandReg, PCD_Idle);
        writeReg(ComIrqReg, 0x7F);
        writeReg(FIFOLevelReg, 0x80);
        for (uint8_t b : cmd) writeReg(FIFODataReg, b);
        writeReg(BitFramingReg, 0x00);
        writeReg(CommandReg, PCD_Transceive);
        setBitMask(BitFramingReg, 0x80);

        waitIrq(0x30);
        stopCrypto();
        return true;
    }

    bool readBlock(uint8_t blockAddr, std::array<uint8_t, 16>& out) {
        std::array<uint8_t, 4> cmd{};
        cmd[0] = PICC_READ;
        cmd[1] = blockAddr;
        auto crc = calculateCRC(std::vector<uint8_t>(cmd.begin(), cmd.begin() + 2));
        cmd[2] = crc[0];
        cmd[3] = crc[1];

        writeReg(CommandReg, PCD_Idle);
        writeReg(ComIrqReg, 0x7F);
        writeReg(FIFOLevelReg, 0x80);
        for (uint8_t b : cmd) writeReg(FIFODataReg, b);
        writeReg(BitFramingReg, 0x00);
        writeReg(CommandReg, PCD_Transceive);
        setBitMask(BitFramingReg, 0x80);

        if (!waitIrq(0x30)) return false;

        uint8_t error = readReg(ErrorReg);
        if (error & 0x1B) return false;

        uint8_t fifoLevel = readReg(FIFOLevelReg);
        if (fifoLevel < 16) return false;

        for (int i = 0; i < 16; ++i) {
            out[i] = readReg(FIFODataReg);
        }
        return true;
    }

    bool writeBlock(uint8_t blockAddr, const std::array<uint8_t, 16>& data) {
        std::array<uint8_t, 4> cmd{};
        cmd[0] = PICC_WRITE;
        cmd[1] = blockAddr;
        auto crc1 = calculateCRC(std::vector<uint8_t>(cmd.begin(), cmd.begin() + 2));
        cmd[2] = crc1[0];
        cmd[3] = crc1[1];

        if (!transceiveExpectAck(cmd.data(), cmd.size())) {
            return false;
        }

        std::array<uint8_t, 18> buf{};
        for (int i = 0; i < 16; ++i) buf[i] = data[i];
        auto crc2 = calculateCRC(std::vector<uint8_t>(buf.begin(), buf.begin() + 16));
        buf[16] = crc2[0];
        buf[17] = crc2[1];

        if (!transceiveExpectAck(buf.data(), buf.size())) {
            return false;
        }

        return true;
    }

    bool readText48(const std::vector<uint8_t>& uid, std::string& text) {
        text.clear();
        const std::array<uint8_t, 6> defaultKey{0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

        std::array<uint8_t, 16> b8{}, b9{}, b10{};

        if (!authA(8, defaultKey, uid)) return false;
        if (!readBlock(8, b8)) { stopCrypto(); return false; }

        if (!authA(9, defaultKey, uid)) { stopCrypto(); return false; }
        if (!readBlock(9, b9)) { stopCrypto(); return false; }

        if (!authA(10, defaultKey, uid)) { stopCrypto(); return false; }
        if (!readBlock(10, b10)) { stopCrypto(); return false; }

        stopCrypto();

        std::string tmp;
        tmp.reserve(48);
        for (uint8_t c : b8)  tmp.push_back(static_cast<char>(c));
        for (uint8_t c : b9)  tmp.push_back(static_cast<char>(c));
        for (uint8_t c : b10) tmp.push_back(static_cast<char>(c));

        while (!tmp.empty() && (tmp.back() == '\0' || tmp.back() == ' ')) {
            tmp.pop_back();
        }

        text = tmp;
        return true;
    }

    bool writeText48(const std::vector<uint8_t>& uid, const std::string& input) {
        const std::array<uint8_t, 6> defaultKey{0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

        std::string data = input;
        if (data.size() > 48) data.resize(48);
        while (data.size() < 48) data.push_back(' ');

        std::array<uint8_t, 16> b8{}, b9{}, b10{};
        std::memcpy(b8.data(),  data.data(),      16);
        std::memcpy(b9.data(),  data.data() + 16, 16);
        std::memcpy(b10.data(), data.data() + 32, 16);

        if (!authA(8, defaultKey, uid)) return false;
        if (!writeBlock(8, b8)) { stopCrypto(); return false; }

        if (!authA(9, defaultKey, uid)) { stopCrypto(); return false; }
        if (!writeBlock(9, b9)) { stopCrypto(); return false; }

        if (!authA(10, defaultKey, uid)) { stopCrypto(); return false; }
        if (!writeBlock(10, b10)) { stopCrypto(); return false; }

        stopCrypto();
        return true;
    }

    bool clearText48(const std::vector<uint8_t>& uid) {
        return writeText48(uid, "");
    }

    static std::string uidToString(const std::vector<uint8_t>& uid) {
        std::ostringstream oss;
        for (size_t i = 0; i < uid.size(); ++i) {
            if (i) oss << ":";
            oss << std::hex << std::uppercase << std::setw(2) << std::setfill('0')
                << static_cast<int>(uid[i]);
        }
        return oss.str();
    }

private:
    static constexpr uint8_t CommandReg     = 0x01;
    static constexpr uint8_t ComIrqReg      = 0x04;
    static constexpr uint8_t DivIrqReg      = 0x05;
    static constexpr uint8_t ErrorReg       = 0x06;
    static constexpr uint8_t Status2Reg     = 0x08;
    static constexpr uint8_t FIFODataReg    = 0x09;
    static constexpr uint8_t FIFOLevelReg   = 0x0A;
    static constexpr uint8_t ControlReg     = 0x0C;
    static constexpr uint8_t BitFramingReg  = 0x0D;
    static constexpr uint8_t ModeReg        = 0x11;
    static constexpr uint8_t TxControlReg   = 0x14;
    static constexpr uint8_t TxASKReg       = 0x15;
    static constexpr uint8_t CRCResultRegM  = 0x21;
    static constexpr uint8_t CRCResultRegL  = 0x22;
    static constexpr uint8_t TModeReg       = 0x2A;
    static constexpr uint8_t TPrescalerReg  = 0x2B;
    static constexpr uint8_t TReloadRegH    = 0x2C;
    static constexpr uint8_t TReloadRegL    = 0x2D;
    static constexpr uint8_t VersionReg     = 0x37;

    static constexpr uint8_t PCD_Idle       = 0x00;
    static constexpr uint8_t PCD_MFAuthent  = 0x0E;
    static constexpr uint8_t PCD_Transceive = 0x0C;
    static constexpr uint8_t PCD_CalcCRC    = 0x03;
    static constexpr uint8_t PCD_SoftReset  = 0x0F;

    static constexpr uint8_t PICC_REQIDL    = 0x26;
    static constexpr uint8_t PICC_ANTICOLL  = 0x93;
    static constexpr uint8_t PICC_SELECTTAG = 0x93;
    static constexpr uint8_t PICC_AUTHENT1A = 0x60;
    static constexpr uint8_t PICC_READ      = 0x30;
    static constexpr uint8_t PICC_WRITE     = 0xA0;

    std::string device_;
    uint32_t speed_;
    int fd_ = -1;
    uint8_t mode_ = 0;
    uint8_t bits_ = 8;

    void openSpi() {
        fd_ = open(device_.c_str(), O_RDWR);
        if (fd_ < 0) {
            throw std::runtime_error("Cannot open SPI device: " + device_);
        }

        if (ioctl(fd_, SPI_IOC_WR_MODE, &mode_) < 0 ||
            ioctl(fd_, SPI_IOC_WR_BITS_PER_WORD, &bits_) < 0 ||
            ioctl(fd_, SPI_IOC_WR_MAX_SPEED_HZ, &speed_) < 0) {
            close(fd_);
            throw std::runtime_error("Cannot configure SPI");
        }
    }

    void writeReg(uint8_t reg, uint8_t value) {
        uint8_t tx[2] = {
            static_cast<uint8_t>((reg << 1) & 0x7E),
            value
        };
        uint8_t rx[2] = {0, 0};

        struct spi_ioc_transfer tr{};
        tr.tx_buf = reinterpret_cast<unsigned long>(tx);
        tr.rx_buf = reinterpret_cast<unsigned long>(rx);
        tr.len = 2;
        tr.speed_hz = speed_;
        tr.bits_per_word = bits_;

        if (ioctl(fd_, SPI_IOC_MESSAGE(1), &tr) < 1) {
            throw std::runtime_error("SPI register write failed");
        }
    }

    uint8_t readReg(uint8_t reg) {
        uint8_t tx[2] = {
            static_cast<uint8_t>(((reg << 1) & 0x7E) | 0x80),
            0x00
        };
        uint8_t rx[2] = {0, 0};

        struct spi_ioc_transfer tr{};
        tr.tx_buf = reinterpret_cast<unsigned long>(tx);
        tr.rx_buf = reinterpret_cast<unsigned long>(rx);
        tr.len = 2;
        tr.speed_hz = speed_;
        tr.bits_per_word = bits_;

        if (ioctl(fd_, SPI_IOC_MESSAGE(1), &tr) < 1) {
            throw std::runtime_error("SPI register read failed");
        }
        return rx[1];
    }

    void setBitMask(uint8_t reg, uint8_t mask) {
        writeReg(reg, readReg(reg) | mask);
    }

    void clearBitMask(uint8_t reg, uint8_t mask) {
        writeReg(reg, readReg(reg) & (~mask));
    }

    bool waitIrq(uint8_t mask, int loops = 2000) {
        while (loops-- > 0) {
            uint8_t n = readReg(ComIrqReg);
            if (n & mask) return true;
            if (n & 0x01) return false;
            usleep(100);
        }
        return false;
    }

    std::array<uint8_t, 2> calculateCRC(const std::vector<uint8_t>& data) {
        writeReg(CommandReg, PCD_Idle);
        writeReg(DivIrqReg, 0x04);
        writeReg(FIFOLevelReg, 0x80);

        for (uint8_t b : data) writeReg(FIFODataReg, b);
        writeReg(CommandReg, PCD_CalcCRC);

        int i = 5000;
        while (i-- > 0) {
            uint8_t n = readReg(DivIrqReg);
            if (n & 0x04) break;
        }

        return {readReg(CRCResultRegL), readReg(CRCResultRegM)};
    }

    bool transceiveExpectAck(const uint8_t* data, size_t len) {
        writeReg(CommandReg, PCD_Idle);
        writeReg(ComIrqReg, 0x7F);
        writeReg(FIFOLevelReg, 0x80);

        for (size_t i = 0; i < len; ++i) {
            writeReg(FIFODataReg, data[i]);
        }

        writeReg(BitFramingReg, 0x00);
        writeReg(CommandReg, PCD_Transceive);
        setBitMask(BitFramingReg, 0x80);

        if (!waitIrq(0x30)) return false;

        uint8_t error = readReg(ErrorReg);
        if (error & 0x1B) return false;

        uint8_t fifoLevel = readReg(FIFOLevelReg);
        if (fifoLevel == 0) return false;

        uint8_t ack = readReg(FIFODataReg);
        return ((ack & 0x0F) == 0x0A);
    }

    void antennaOn() {
        uint8_t value = readReg(TxControlReg);
        if ((value & 0x03) != 0x03) {
            setBitMask(TxControlReg, 0x03);
        }
    }

    void init() {
        writeReg(CommandReg, PCD_SoftReset);
        usleep(50000);

        writeReg(TModeReg, 0x8D);
        writeReg(TPrescalerReg, 0x3E);
        writeReg(TReloadRegL, 30);
        writeReg(TReloadRegH, 0);
        writeReg(TxASKReg, 0x40);
        writeReg(ModeReg, 0x3D);

        antennaOn();

        uint8_t version = readReg(VersionReg);
        if (version == 0x00 || version == 0xFF) {
            throw std::runtime_error("Invalid VersionReg response; check power and SPI wiring");
        }
    }
};

int main() {
    try {
        RC522 rc522("/dev/spidev0.0", 1000000);

        while (true) {
            std::cout << "\n1) Read UID\n";
            std::cout << "2) Read text (blocks 8-10)\n";
            std::cout << "3) Write text (enter text, then present tag)\n";
            std::cout << "4) Clear text\n";
            std::cout << "5) Exit\n";
            std::cout << "Choice: ";

            int choice = 0;
            std::cin >> choice;
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

            if (choice == 5) break;

            if (choice == 1) {
                std::cout << "Present the tag...\n";
                std::vector<uint8_t> uid;
                while (!rc522.readUID(uid)) usleep(200000);
                std::cout << "UID: " << RC522::uidToString(uid) << "\n";
            }
            else if (choice == 2) {
                std::cout << "Present the tag...\n";
                std::vector<uint8_t> uid;
                while (!rc522.readUID(uid)) usleep(200000);

                std::cout << "UID: " << RC522::uidToString(uid) << "\n";

                uint8_t sak = 0;
                if (!rc522.selectTag(uid, sak)) {
                    std::cout << "Tag selection failed\n";
                    continue;
                }

                std::string text;
                if (rc522.readText48(uid, text)) {
                    std::cout << "Text: [" << text << "]\n";
                } else {
                    std::cout << "Read failed\n";
                }

                rc522.haltCard();
            }
            else if (choice == 3) {
                std::string text;
                std::cout << "Text to write (up to 48 ASCII characters): ";
                std::getline(std::cin, text);

                std::cout << "Present the tag now...\n";
                std::vector<uint8_t> uid;
                while (!rc522.readUID(uid)) usleep(200000);

                std::cout << "UID: " << RC522::uidToString(uid) << "\n";

                uint8_t sak = 0;
                if (!rc522.selectTag(uid, sak)) {
                    std::cout << "Tag selection failed\n";
                    continue;
                }

                if (rc522.writeText48(uid, text)) {
                    std::cout << "Write succeeded\n";
                } else {
                    std::cout << "Write failed\n";
                }

                rc522.haltCard();
            }
            else if (choice == 4) {
                std::cout << "Present the tag...\n";
                std::vector<uint8_t> uid;
                while (!rc522.readUID(uid)) usleep(200000);

                std::cout << "UID: " << RC522::uidToString(uid) << "\n";

                uint8_t sak = 0;
                if (!rc522.selectTag(uid, sak)) {
                    std::cout << "Tag selection failed\n";
                    continue;
                }

                if (rc522.clearText48(uid)) {
                    std::cout << "Text cleared\n";
                } else {
                    std::cout << "Clear failed\n";
                }

                rc522.haltCard();
            }
            else {
                std::cout << "Invalid choice\n";
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }

    return 0;
}
