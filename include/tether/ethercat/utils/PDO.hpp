#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>
#include "tether/ethercat/CoEManager.hpp"  // for CoEManager
#include "tether/ethercat/CustomPDOMapping.hpp"

namespace EtherCAT {
namespace Utils {

struct PDOFieldDescriptor {
    uint16_t index;
    uint8_t subindex;
    uint16_t offset;
    uint8_t size;
    const char* description;
};

/**
 * Read PDO mapping entries from a slave via SDO into the canonical
 * PDO::CustomMapping representation.  The PDO direction is inferred from
 * the mapping-object index range (0x1600-0x17FF Rx, 0x1A00-0x1BFF Tx).
 *
 * @param coe          Reference to an initialized CoE manager
 * @param pdo_index    PDO mapping object index (e.g. 0x1705 or 0x1B04)
 * @param out_mapping  Mapping object to replace with the decoded entries
 * @param timeout_ms   Timeout passed to individual SDO reads
 * @return `true` if the entry count could be read; `false` otherwise
 */
bool readPDOMapping(CoE::CoEManager& coe,
                    uint16_t pdo_index,
                    PDO::CustomMapping& out_mapping,
                    uint32_t timeout_ms = SDO::kDefaultSDOTimeoutMs);

/**
 * Write one canonical PDO mapping object through CoE using the CiA 301
 * sequence: clear subindex 0, write all entries in order, restore the count.
 * The mapping is validated before the first write.
 *
 * This helper is for intentional mapping rewrites that do not constitute a
 * master-side custom PDO registration.  Applications that want Tether to
 * allocate/access the PDO process image should use Slave::configureCustomPDO()
 * instead.
 */
bool writePDOMapping(CoE::CoEManager& coe,
                     const PDO::CustomMapping& mapping,
                     uint32_t timeout_ms = SDO::kDefaultSDOTimeoutMs);

/**Format one decoded PDO mapping for logging. */
std::string pdoMappingToString(const PDO::CustomMapping& mapping);

/**
 * Read a PDO mapping and log the formatted results.
 *
 * @param coe        Reference to a CoE manager.
 * @param pdo_index  PDO mapping index (e.g. 0x1705 or 0x1B04).
 * @param tag        Logging tag; defaults to "PDO".
 * @param timeout_ms SDO timeout in milliseconds.
 */
void printPDOMapping(CoE::CoEManager& coe,
                     uint16_t pdo_index,
                     const char* tag = "PDO",
                     uint32_t timeout_ms = SDO::kDefaultSDOTimeoutMs);

/**
 * Format a PDO buffer into a human-readable multi-line string.
 *
 * If `fields` is null or `field_count` is 0, a raw hexdump is produced.
 */
std::string pdoToString(bool is_tx,
                        uint16_t pdo_index,
                        const uint8_t* buffer,
                        size_t buffer_size,
                        const PDOFieldDescriptor* fields = nullptr,
                        size_t field_count = 0);

} // namespace Utils
} // namespace EtherCAT
