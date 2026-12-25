/**
 * @file FoEHandler.cpp
 * @brief File over EtherCAT (FoE) Mailbox Handler Implementation
 */

#include "slave/mailbox/IMailboxHandler.hpp"
#include "slave/core/SlaveCore.hpp"
#include "slave/core/SlaveTypes.hpp"
#include "slave/logging/SlaveLogger.hpp"

#include <algorithm>
#include <cstring>
#include <functional>
#include <vector>
#include <map>
#include <deque>

namespace EtherCAT {
namespace slave {

// ============================================================================
// FoE Constants
// ============================================================================

namespace {
    // FoE OpCodes
    constexpr uint8_t FOE_OP_READ_REQUEST = 1;
    constexpr uint8_t FOE_OP_WRITE_REQUEST = 2;
    constexpr uint8_t FOE_OP_DATA = 3;
    constexpr uint8_t FOE_OP_ACK = 4;
    constexpr uint8_t FOE_OP_ERROR = 5;
    constexpr uint8_t FOE_OP_BUSY = 6;
    
    // FoE Error Codes
    constexpr uint32_t FOE_ERR_NOT_DEFINED = 0x8000;
    constexpr uint32_t FOE_ERR_NOT_FOUND = 0x8001;
    constexpr uint32_t FOE_ERR_ACCESS_DENIED = 0x8002;
    constexpr uint32_t FOE_ERR_DISK_FULL = 0x8003;
    constexpr uint32_t FOE_ERR_ILLEGAL = 0x8004;
    constexpr uint32_t FOE_ERR_PACKET_NUMBER = 0x8005;
    constexpr uint32_t FOE_ERR_ALREADY_EXISTS = 0x8006;
    constexpr uint32_t FOE_ERR_NO_USER = 0x8007;
    constexpr uint32_t FOE_ERR_BOOTSTRAP_ONLY = 0x8008;
    constexpr uint32_t FOE_ERR_NOT_IN_BOOTSTRAP = 0x8009;
    constexpr uint32_t FOE_ERR_NO_RIGHTS = 0x800A;
    constexpr uint32_t FOE_ERR_PROGRAM_ERROR = 0x800B;

    // Maximum accumulated size of a single FoE write transfer. Firmware
    // images are well below this; the bound stops a hostile master from
    // exhausting memory with an endless DATA stream.
    constexpr size_t kMaxFoETransferSize = 8 * 1024 * 1024;

    // Virtual filesystem bounds.  A WRQ to a new filename creates a file on
    // completion, so without a cap a hostile master could grow files_
    // indefinitely (each entry up to kMaxFoETransferSize).
    constexpr size_t kMaxFoEFiles = 32;
    constexpr size_t kMaxFoETotalBytes = 32 * 1024 * 1024;
}

// ============================================================================
// Virtual File System
// ============================================================================

/**
 * Virtual file for FoE transfers
 */
struct VirtualFile {
    std::string name;
    std::vector<uint8_t> data;
    bool readOnly;
    bool bootstrapOnly;
    
    // Callbacks for dynamic files
    std::function<std::vector<uint8_t>()> readCallback;
    std::function<bool(const std::vector<uint8_t>&)> writeCallback;
};

// ============================================================================
// FoE Transfer State
// ============================================================================

struct FoETransferState {
    bool active{false};
    bool isRead{false};
    std::string fileName;
    std::vector<uint8_t> data;
    size_t offset{0};
    uint32_t packetNumber{0};
    uint32_t password{0};
};

// ============================================================================
// FoEHandler Implementation
// ============================================================================

class FoEHandler : public IMailboxHandler {
public:
    explicit FoEHandler(SlaveCore* core)
        : core_(core)
    {
        // Register standard files
        registerFile("firmware.bin", {}, false, true);  // Firmware (bootstrap only)
        registerFile("config.bin", {}, false, false);   // Configuration
        registerFile("eeprom.bin", {}, false, false);   // EEPROM content
    }
    
    ~FoEHandler() override = default;
    
    MailboxProtocol getProtocol() const override { return MailboxProtocol::FoE; }
    const char* getProtocolName() const override { return "FoE"; }
    
    void reset() override {
        transfer_.active = false;
        transfer_.data.clear();
        transfer_.offset = 0;
        transfer_.packetNumber = 0;
        transfer_.fileName.clear();
        transfer_.isRead = false;
        pendingResponses_.clear();
    }
    
    bool processRequest(const uint8_t* data, size_t length,
                       uint8_t* response, size_t& responseLength) override {
        /* The mailbox frame arrives WITH the 6-byte MbxHeader —
           same contract as CoEHandler.  Parse it, dispatch on the
           FoE payload, then wrap the reply in a MbxHeader. */
        if (length < 12) return false;
        const uint16_t mbxLen = uint16_t(data[0]) |
                                (uint16_t(data[1]) << 8);
        const uint8_t mbxPrio = data[4];
        const uint8_t mbxType = data[5] & 0x0F;
        const uint8_t mbxCnt  = (data[5] >> 4) & 0x0F;
        if (mbxType != 0x04 /*FoE*/) return false;
        if (mbxLen < 1 ||
            size_t(mbxLen) + 6 > length) return false;

        uint8_t pay[240];
        size_t payLen = sizeof(pay);
        if (!dispatchFoe(data + 6, size_t(mbxLen), pay, payLen))
            return false;
        /* A zero-length FoE reply (e.g. final read-transfer ACK)
           means "no response" — writing a header-only SM1 frame
           would leave MailboxStatus set and wedge the next request. */
        if (payLen == 0) return false;
        if (responseLength < payLen + 6) {
            responseLength = payLen + 6;
            return false;
        }
        response[0] = uint8_t(payLen);
        response[1] = uint8_t(payLen >> 8);
        response[2] = 0x00; response[3] = 0x10;   /* addr 0x1000 */
        response[4] = mbxPrio;
        response[5] = uint8_t((((mbxCnt + 1) & 0x07) << 4) | 0x04);
        std::memcpy(response + 6, pay, payLen);
        responseLength = payLen + 6;
        return true;
    }

    /* FoE-protocol dispatch — `data`/`length` is the payload after
       the MbxHeader; `response` receives the raw FoE reply. */
    bool dispatchFoe(const uint8_t* data, size_t length,
                     uint8_t* response, size_t& responseLength) {
        if (length < 6) {
            return sendError(FOE_ERR_ILLEGAL, "Invalid request", response, responseLength);
        }

        uint8_t opCode = data[0];

        switch (opCode) {
            case FOE_OP_READ_REQUEST:
                return handleReadRequest(data, length, response, responseLength);

            case FOE_OP_WRITE_REQUEST:
                return handleWriteRequest(data, length, response, responseLength);

            case FOE_OP_DATA:
                return handleData(data, length, response, responseLength);

            case FOE_OP_ACK:
                return handleAck(data, length, response, responseLength);

            default:
                return sendError(FOE_ERR_ILLEGAL, "Unknown opcode", response, responseLength);
        }
    }
    
    bool hasPendingResponse() const override {
        return !pendingResponses_.empty();
    }

    bool getPendingResponse(uint8_t* response,
                            size_t& responseLen) override {
        if (pendingResponses_.empty()) return false;
        const auto& msg = pendingResponses_.front();
        if (msg.size() > responseLen) return false;
        std::memcpy(response, msg.data(), msg.size());
        responseLen = msg.size();
        pendingResponses_.pop_front();
        return true;
    }

    // Transfer management (not part of IMailboxHandler, but useful)
    bool isTransferActive() const {
        return transfer_.active;
    }
    
    void abortTransfer() {
        transfer_.active = false;
        transfer_.data.clear();
        transfer_.offset = 0;
    }
    
    // File management
    void registerFile(const std::string& name, const std::vector<uint8_t>& data,
                     bool readOnly = false, bool bootstrapOnly = false) {
        VirtualFile file;
        file.name = name;
        file.data = data;
        file.readOnly = readOnly;
        file.bootstrapOnly = bootstrapOnly;
        files_[name] = file;
    }
    
    void registerDynamicFile(const std::string& name,
                            std::function<std::vector<uint8_t>()> readCallback,
                            std::function<bool(const std::vector<uint8_t>&)> writeCallback) {
        VirtualFile file;
        file.name = name;
        file.readOnly = (writeCallback == nullptr);
        file.bootstrapOnly = false;
        file.readCallback = readCallback;
        file.writeCallback = writeCallback;
        files_[name] = file;
    }
    
    void setFileData(const std::string& name, const std::vector<uint8_t>& data) {
        auto it = files_.find(name);
        if (it != files_.end()) {
            it->second.data = data;
        }
    }
    
    std::vector<uint8_t> getFileData(const std::string& name) const {
        auto it = files_.find(name);
        if (it != files_.end()) {
            if (it->second.readCallback) {
                return it->second.readCallback();
            }
            return it->second.data;
        }
        return {};
    }
    
private:
    bool handleReadRequest(const uint8_t* data, size_t length,
                          uint8_t* response, size_t& responseLength) {
        // Extract password (4 bytes after opcode)
        uint32_t password = data[2] | (data[3] << 8) | (data[4] << 16) | (data[5] << 24);
        
        // Extract filename (null-terminated string after password)
        std::string fileName;
        if (length > 6) {
            fileName = std::string(reinterpret_cast<const char*>(data + 6), length - 6);
            // Remove null terminator if present
            size_t nullPos = fileName.find('\0');
            if (nullPos != std::string::npos) {
                fileName = fileName.substr(0, nullPos);
            }
        }
        
        // Find file
        auto it = files_.find(fileName);
        if (it == files_.end()) {
            return sendError(FOE_ERR_NOT_FOUND, "File not found", response, responseLength);
        }
        
        VirtualFile& file = it->second;
        
        // Check bootstrap restriction
        if (file.bootstrapOnly && core_ && core_->getState() != SlaveState::BOOT) {
            return sendError(FOE_ERR_NOT_FOUND, "File only available in Bootstrap", 
                           response, responseLength);
        }
        
        // Start transfer
        transfer_.active = true;
        transfer_.isRead = true;
        transfer_.fileName = fileName;
        transfer_.password = password;
        transfer_.packetNumber = 1;
        transfer_.offset = 0;
        
        // Get file data
        if (file.readCallback) {
            transfer_.data = file.readCallback();
        } else {
            transfer_.data = file.data;
        }
        
        log(SlaveLogLevel::Info, SlaveLogCategory::FoE,
            "Read request for '{}', {} bytes", fileName, transfer_.data.size());

        /* FoE RRQ handshake: ACK packet 0 carrying the file size
           (op, rsv, blockNo u32, size u32 = 10 bytes).  The master
           then polls the read mailbox for DATA blocks without
           further requests — queue the first (and, for the 128-byte
           mailbox SMs used here, only) DATA block as an unsolicited
           pending response. */
        if (responseLength < 10) {
            responseLength = 10;
            return false;
        }
        response[0] = FOE_OP_ACK;
        response[1] = 0;
        std::memset(response + 2, 0, 8);
        const uint32_t sz =
            static_cast<uint32_t>(transfer_.data.size());
        response[6] = uint8_t(sz);
        response[7] = uint8_t(sz >> 8);
        response[8] = uint8_t(sz >> 16);
        response[9] = uint8_t(sz >> 24);
        responseLength = 10;
        queueReadDataBlock();
        return true;
    }

    /* Build one FoE DATA message for the pending read transfer,
       wrap it in a MbxHeader, and queue it as an unsolicited SM1
       image.  Payload is capped so the whole frame fits the 128-byte
       mailbox SM (6 + 6 + payload <= 128). */
    void queueReadDataBlock() {
        constexpr size_t kPayCap = 110;
        const size_t remaining = transfer_.data.size() - transfer_.offset;
        const size_t pay = std::min(remaining, kPayCap);
        uint8_t foe[6 + kPayCap];
        foe[0] = FOE_OP_DATA;
        foe[1] = 0;
        const uint32_t blk = transfer_.packetNumber;
        foe[2] = uint8_t(blk);
        foe[3] = uint8_t(blk >> 8);
        foe[4] = uint8_t(blk >> 16);
        foe[5] = uint8_t(blk >> 24);
        if (pay)
            std::memcpy(foe + 6, transfer_.data.data() + transfer_.offset, pay);
        transfer_.offset += pay;
        ++transfer_.packetNumber;
        const size_t foeLen = 6 + pay;
        uint8_t frame[128];
        frame[0] = uint8_t(foeLen);
        frame[1] = uint8_t(foeLen >> 8);
        frame[2] = 0x00; frame[3] = 0x10;   /* mailbox addr 0x1000 */
        frame[4] = 0;
        frame[5] = uint8_t((((mbxCnt_ + 1) & 0x07) << 4) | 0x04);
        ++mbxCnt_;
        std::memcpy(frame + 6, foe, foeLen);
        pendingResponses_.emplace_back(frame,
            frame + 6 + foeLen);
    }
    
    bool handleWriteRequest(const uint8_t* data, size_t length,
                           uint8_t* response, size_t& responseLength) {
        // Extract password
        uint32_t password = data[2] | (data[3] << 8) | (data[4] << 16) | (data[5] << 24);
        
        // Extract filename
        std::string fileName;
        if (length > 6) {
            fileName = std::string(reinterpret_cast<const char*>(data + 6), length - 6);
            size_t nullPos = fileName.find('\0');
            if (nullPos != std::string::npos) {
                fileName = fileName.substr(0, nullPos);
            }
        }
        
        // Find or create file
        auto it = files_.find(fileName);
        if (it != files_.end()) {
            VirtualFile& file = it->second;

            if (file.readOnly) {
                return sendError(FOE_ERR_ACCESS_DENIED, "File is read-only",
                               response, responseLength);
            }

            if (file.bootstrapOnly && core_ && core_->getState() != SlaveState::BOOT) {
                return sendError(FOE_ERR_ACCESS_DENIED, "File only writable in Bootstrap",
                               response, responseLength);
            }
        } else if (files_.size() >= kMaxFoEFiles) {
            return sendError(FOE_ERR_DISK_FULL, "Too many files",
                           response, responseLength);
        }
        
        // Start transfer
        transfer_.active = true;
        transfer_.isRead = false;
        transfer_.fileName = fileName;
        transfer_.password = password;
        transfer_.packetNumber = 0;
        transfer_.offset = 0;
        transfer_.data.clear();
        
        log(SlaveLogLevel::Info, SlaveLogCategory::FoE, "Write request for '{}'", fileName);
        
        // Send ACK for packet 0 (ready to receive)
        return sendAck(0, response, responseLength);
    }
    
    bool handleData(const uint8_t* data, size_t length,
                   uint8_t* response, size_t& responseLength) {
        if (!transfer_.active || transfer_.isRead) {
            return sendError(FOE_ERR_ILLEGAL, "No write transfer active", 
                           response, responseLength);
        }
        
        // Extract packet number
        uint32_t packetNum = data[2] | (data[3] << 8) | (data[4] << 16) | (data[5] << 24);
        
        // Check packet number
        if (packetNum != transfer_.packetNumber + 1) {
            return sendError(FOE_ERR_PACKET_NUMBER, "Wrong packet number",
                           response, responseLength);
        }
        
        transfer_.packetNumber = packetNum;
        
        // Append data — bounded so a hostile master cannot exhaust memory
        // with an unbounded write transfer.
        size_t dataLen = length - 6;
        const uint8_t* fileData = data + 6;
        if (transfer_.data.size() + dataLen > kMaxFoETransferSize) {
            abortTransfer();
            return sendError(FOE_ERR_DISK_FULL, "File too large",
                           response, responseLength);
        }
        transfer_.data.insert(transfer_.data.end(), fileData, fileData + dataLen);
        
        // A write transfer ends on an explicit empty DATA block (the
        // master's close/terminator).  Payload length alone cannot
        // signal completion: mailbox SMs are typically 128 bytes, so
        // every legal DATA block is far below the nominal 512-byte
        // FoE buffer and a "short packet" heuristic would finalize
        // the transfer on the first chunk.
        if (dataLen == 0) {
            if (!completeWriteTransfer()) {
                return sendError(FOE_ERR_DISK_FULL, "Filesystem full",
                               response, responseLength);
            }
        }
        
        // Send ACK
        return sendAck(packetNum, response, responseLength);
    }
    
    bool handleAck(const uint8_t* data, size_t length,
                  uint8_t* response, size_t& responseLength) {
        if (!transfer_.active || !transfer_.isRead) {
            return sendError(FOE_ERR_ILLEGAL, "No read transfer active",
                           response, responseLength);
        }
        
        // Extract acknowledged packet number.  queueReadDataBlock()
        // pre-increments transfer_.packetNumber after sending a block,
        // so the ACK refers to packetNumber - 1.
        uint32_t ackPacket = data[2] | (data[3] << 8) | (data[4] << 16) | (data[5] << 24);

        if (ackPacket + 1 != transfer_.packetNumber) {
            return sendError(FOE_ERR_PACKET_NUMBER, "Wrong ACK number",
                           response, responseLength);
        }
        
        // Check if transfer complete
        if (transfer_.offset >= transfer_.data.size()) {
            log(SlaveLogLevel::Info, SlaveLogCategory::FoE, 
                "Read transfer complete: '{}', {} bytes", 
                transfer_.fileName, transfer_.data.size());
            transfer_.active = false;
            responseLength = 0;
            return true;
        }
        
        // Queue the next DATA block as an unsolicited SM1 image —
        // the master's FoEManager ACKs fire-and-forget and never
        // reads a response, so sendDataPacket()'s reply slot would
        // strand the block.  packetNumber already holds the next
        // block number (queueReadDataBlock pre-increments).
        queueReadDataBlock();
        responseLength = 0;
        return true;
    }
    
    size_t totalFileBytes() const {
        size_t total = 0;
        for (const auto& [name, file] : files_) {
            total += file.data.size();
        }
        return total;
    }

    bool completeWriteTransfer() {
        // Find file and update
        auto it = files_.find(transfer_.fileName);
        if (it != files_.end()) {
            VirtualFile& file = it->second;

            if (file.writeCallback) {
                if (!file.writeCallback(transfer_.data)) {
                    log(SlaveLogLevel::Error, SlaveLogCategory::FoE,
                        "Write callback failed for '{}'", transfer_.fileName);
                }
            } else {
                // Enforce the total-bytes cap on net growth of the store.
                if (totalFileBytes() - file.data.size() + transfer_.data.size()
                        > kMaxFoETotalBytes) {
                    log(SlaveLogLevel::Warning, SlaveLogCategory::FoE,
                        "Refusing to store '{}': filesystem full",
                        transfer_.fileName);
                    transfer_.active = false;
                    return false;
                }
                file.data = transfer_.data;
            }
        } else {
            if (files_.size() >= kMaxFoEFiles ||
                totalFileBytes() + transfer_.data.size() > kMaxFoETotalBytes) {
                log(SlaveLogLevel::Warning, SlaveLogCategory::FoE,
                    "Refusing to store '{}': filesystem full",
                    transfer_.fileName);
                transfer_.active = false;
                return false;
            }
            // Create new file
            VirtualFile file;
            file.name = transfer_.fileName;
            file.data = transfer_.data;
            file.readOnly = false;
            file.bootstrapOnly = false;
            files_[transfer_.fileName] = file;
        }

        log(SlaveLogLevel::Info, SlaveLogCategory::FoE,
            "Write transfer complete: '{}', {} bytes",
            transfer_.fileName, transfer_.data.size());

        transfer_.active = false;
        return true;
    }
    
    bool sendDataPacket(uint8_t* response, size_t& responseLength) {
        // responseLength on input holds the response buffer capacity.
        // Use it instead of the hardcoded 512 to prevent buffer overflow.
        size_t bufCap = responseLength;
        if (bufCap < 6) return false;
        size_t maxDataSize = bufCap - 6;
        size_t remaining = transfer_.data.size() - transfer_.offset;
        size_t dataLen = std::min(remaining, maxDataSize);
        
        response[0] = FOE_OP_DATA;
        response[1] = 0;  // Reserved
        response[2] = transfer_.packetNumber & 0xFF;
        response[3] = (transfer_.packetNumber >> 8) & 0xFF;
        response[4] = (transfer_.packetNumber >> 16) & 0xFF;
        response[5] = (transfer_.packetNumber >> 24) & 0xFF;
        
        memcpy(response + 6, transfer_.data.data() + transfer_.offset, dataLen);
        transfer_.offset += dataLen;
        
        responseLength = 6 + dataLen;
        return true;
    }
    
    bool sendAck(uint32_t packetNumber, uint8_t* response, size_t& responseLength) {
        // responseLength on input holds the response buffer capacity.
        if (responseLength < 6) return false;
        response[0] = FOE_OP_ACK;
        response[1] = 0;
        response[2] = packetNumber & 0xFF;
        response[3] = (packetNumber >> 8) & 0xFF;
        response[4] = (packetNumber >> 16) & 0xFF;
        response[5] = (packetNumber >> 24) & 0xFF;
        
        responseLength = 6;
        return true;
    }
    
    bool sendError(uint32_t errorCode, const char* errorText,
                  uint8_t* response, size_t& responseLength) {
        // responseLength on input holds the response buffer capacity.
        size_t bufCap = responseLength;
        if (bufCap < 7) return false;  // Need header(6) + at least a NUL
        response[0] = FOE_OP_ERROR;
        response[1] = 0;
        response[2] = errorCode & 0xFF;
        response[3] = (errorCode >> 8) & 0xFF;
        response[4] = (errorCode >> 16) & 0xFF;
        response[5] = (errorCode >> 24) & 0xFF;
        
        size_t textLen = strlen(errorText);
        size_t maxText = bufCap - 7;   // Reserve one byte for the NUL
        if (textLen > maxText) textLen = maxText;
        memcpy(response + 6, errorText, textLen);
        response[6 + textLen] = '\0';
        
        responseLength = 6 + textLen + 1;
        
        transfer_.active = false;
        
        log(SlaveLogLevel::Warning, SlaveLogCategory::FoE,
            "FoE error 0x{:08X}: {}", errorCode, errorText);
        
        return true;
    }
    
    void log(SlaveLogLevel level, SlaveLogCategory category, 
            const char* fmt, auto&&... args) {
        if (core_) {
            // Use core's logger
        }
    }
    
private:
    SlaveCore* core_;
    std::map<std::string, VirtualFile> files_;
    FoETransferState transfer_;
    /* Unsolicited read-side responses — the FoEManager polls the
       read mailbox without sending per-block ACKs, so DATA blocks
       are queued here and pushed by the core when SM1 is free.
       Entries are COMPLETE SM1 images (MbxHeader + FoE payload). */
    std::deque<std::vector<uint8_t>> pendingResponses_;
    uint8_t mbxCnt_ = 0;
};

// Factory function
std::unique_ptr<IMailboxHandler> createFoEHandler(SlaveCore* core) {
    return std::make_unique<FoEHandler>(core);
}

// Factory overload matching header declaration (no SlaveCore)
std::unique_ptr<IMailboxHandler> createFoEHandler(const std::string& rootPath) {
    (void)rootPath;
    return std::make_unique<FoEHandler>(nullptr);
}

}  // namespace slave
}  // namespace EtherCAT
