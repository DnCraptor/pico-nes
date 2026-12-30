#pragma once
#include <stdint.h>

class GameGenie {
public:
    enum class LoadResult { Missing, Loaded, Error, Limited };
    void clear();
    // <cartridge>.cht next to the cartridge or, without one there, in cheats_dir
    LoadResult load(const char* rom_path, const char* cheats_dir);
    unsigned count() const { return entry_count; }
    const char* label(unsigned i) const { return entries[i].label; }
    bool enabled(unsigned i) const { return entries[i].enabled; }
    void toggle(unsigned i);
    bool add_manual(const char* code);

    // NES Game Genie sees the byte from the currently mapped PRG bank.
    bool has_page(uint16_t address) const {
        return active_count && address >= 0x8000 &&
            (active_pages[(address >> 13) & 3] & (1u << ((address >> 8) & 31)));
    }
    uint8_t patch(uint16_t address, uint8_t original) const {
        return has_page(address) ? patch_active(address, original) : original;
    }
private:
    struct Code {
        uint16_t address; // low 15 bits: CPU address; bit 15: compare enabled
        uint8_t value;
        uint8_t compare;
    };
    struct Entry {
        char label[40];
        uint16_t id;
        uint8_t first, size;
        bool enabled;
    };
    static constexpr unsigned max_entries = 64, max_codes = 160;
    static constexpr uint16_t manual_id = UINT16_MAX;
    Entry entries[max_entries];
    Code codes[max_codes];
    uint8_t active[max_codes];
    uint32_t active_pages[4] = {};
    unsigned entry_count = 0, code_count = 0, active_count = 0;
    static bool decode(const char* first, const char* last, Code& code);
    Entry* find(uint16_t id);
    bool append(uint16_t id, const char* text, const char* label, bool enabled, bool& limited);
    void rebuild();
    uint8_t patch_active(uint16_t address, uint8_t original) const;
};
extern GameGenie game_genie;
