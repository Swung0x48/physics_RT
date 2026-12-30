#pragma once

#include <stdint.h>
#include <string>

class CKIpionManager;

namespace physics_rt {
struct JointImage {
    uint32_t size;
    int16_t order[2];
    uint8_t bytes[512];
};

bool joint_block_get(CKIpionManager*, uint32_t id, JointImage& image, std::string& error);
bool joint_block_set(CKIpionManager*, uint32_t id, const JointImage& image, std::string& error);
bool joint_blocks_order(CKIpionManager*, const uint32_t* ids, const int16_t* orders, uint32_t count,
                        uint32_t& moved, std::string& error);
}
