#pragma once
#include <json.hpp>
#include <imgui/imgui.h>
#include <stdint.h>

using nlohmann::json;

namespace bandplan {
    // level 0: a whole band ("2m"); level 1: a segment inside it ("SSB and CW"), drawn on a second row when zoomed in
    struct Band_t {
        std::string name;
        std::string type;
        double start;
        double end;
        int level = 0;
        std::string mode;       // demodulator to select when clicked: NFM, WFM, AM, DSB, USB, CW, LSB, RAW; empty = leave it
        double bandwidth = 0;   // Hz; 0 = leave it
        std::string notes;
    };

    // One frequency: a calling channel, beacon, APRS, a satellite downlink... drawn as a tick on the third row
    struct Marker_t {
        std::string name;
        std::string type;
        double frequency;
        std::string mode;
        double bandwidth = 0;
        std::string notes;
    };

    void to_json(json& j, const Marker_t& m);
    void from_json(const json& j, Marker_t& m);

    void to_json(json& j, const Band_t& b);
    void from_json(const json& j, Band_t& b);

    struct BandPlan_t {
        std::string name;
        std::string countryName;
        std::string countryCode;
        std::string authorName;
        std::string authorURL;
        std::string region;   // "IARU Region 1/2/3" or "Worldwide": the settings filter plans by it
        std::vector<Band_t> bands;
        std::vector<Marker_t> markers;
    };

    void to_json(json& j, const BandPlan_t& b);
    void from_json(const json& j, BandPlan_t& b);

    struct BandPlanColor_t {
        uint32_t colorValue;
        uint32_t transColorValue;
    };

    void to_json(json& j, const BandPlanColor_t& ct);
    void from_json(const json& j, BandPlanColor_t& ct);

    void loadBandPlan(std::string path);
    void loadFromDir(std::string path);
    void loadColorTable(json table);

    extern std::map<std::string, BandPlan_t> bandplans;
    extern std::vector<std::string> bandplanNames;
    extern std::string bandplanNameTxt;
    extern std::map<std::string, BandPlanColor_t> colorTable;
    BandPlanColor_t colorFor(const std::string& type);
    // Demodulator index for a mode name (the radio module's order), -1 when unknown
    int demodIndex(const std::string& mode);
    extern const char* regionNames[];   // "All regions", "IARU Region 1", ...; null terminated
    int regionIndex(const std::string& region);
};