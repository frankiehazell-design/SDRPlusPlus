#include <gui/widgets/bandplan.h>
#include <fstream>
#include <utils/flog.h>
#include <filesystem>
#include <sstream>
#include <iomanip>
#include <algorithm>

namespace bandplan {
    std::map<std::string, BandPlan_t> bandplans;
    std::vector<std::string> bandplanNames;
    std::string bandplanNameTxt;
    std::map<std::string, BandPlanColor_t> colorTable;

    void generateTxt() {
        bandplanNameTxt = "";
        for (int i = 0; i < bandplanNames.size(); i++) {
            bandplanNameTxt += bandplanNames[i];
            bandplanNameTxt += '\0';
        }
    }

    void to_json(json& j, const Band_t& b) {
        j = json{
            { "name", b.name },
            { "type", b.type },
            { "start", b.start },
            { "end", b.end },
        };
    }

    void from_json(const json& j, Band_t& b) {
        j.at("name").get_to(b.name);
        j.at("type").get_to(b.type);
        j.at("start").get_to(b.start);
        j.at("end").get_to(b.end);
        b.level = j.value("level", 0);
        b.mode = j.value("mode", std::string());
        b.bandwidth = j.value("bandwidth", 0.0);
        b.notes = j.value("notes", std::string());
    }

    void to_json(json& j, const Marker_t& m) {
        j = json{ { "name", m.name }, { "type", m.type }, { "frequency", m.frequency } };
        if (!m.mode.empty()) { j["mode"] = m.mode; }
        if (m.bandwidth > 0) { j["bandwidth"] = m.bandwidth; }
        if (!m.notes.empty()) { j["notes"] = m.notes; }
    }

    void from_json(const json& j, Marker_t& m) {
        j.at("name").get_to(m.name);
        m.type = j.value("type", std::string("amateur"));
        j.at("frequency").get_to(m.frequency);
        m.mode = j.value("mode", std::string());
        m.bandwidth = j.value("bandwidth", 0.0);
        m.notes = j.value("notes", std::string());
    }

    void to_json(json& j, const BandPlan_t& b) {
        j = json{
            { "name", b.name },
            { "country_name", b.countryName },
            { "country_code", b.countryCode },
            { "author_name", b.authorName },
            { "author_url", b.authorURL },
            { "region", b.region },
            { "bands", b.bands },
            { "markers", b.markers }
        };
    }

    void from_json(const json& j, BandPlan_t& b) {
        j.at("name").get_to(b.name);
        j.at("country_name").get_to(b.countryName);
        j.at("country_code").get_to(b.countryCode);
        j.at("author_name").get_to(b.authorName);
        j.at("author_url").get_to(b.authorURL);
        j.at("bands").get_to(b.bands);
        b.region = j.value("region", std::string());
        if (j.contains("markers")) { j.at("markers").get_to(b.markers); }
        // Bands first, then segments, each by frequency: the drawing relies on it
        std::stable_sort(b.bands.begin(), b.bands.end(), [](const Band_t& x, const Band_t& y) {
            return x.level != y.level ? x.level < y.level : x.start < y.start;
        });
        std::sort(b.markers.begin(), b.markers.end(), [](const Marker_t& x, const Marker_t& y) { return x.frequency < y.frequency; });
    }

    void to_json(json& j, const BandPlanColor_t& ct) {
        flog::error("ImGui color to JSON not implemented!!!");
    }

    void from_json(const json& j, BandPlanColor_t& ct) {
        std::string col = j.get<std::string>();
        if (col[0] != '#' || !std::all_of(col.begin() + 1, col.end(), ::isxdigit)) {
            return;
        }
        uint8_t r, g, b, a;
        r = std::stoi(col.substr(1, 2), NULL, 16);
        g = std::stoi(col.substr(3, 2), NULL, 16);
        b = std::stoi(col.substr(5, 2), NULL, 16);
        a = std::stoi(col.substr(7, 2), NULL, 16);
        ct.colorValue = IM_COL32(r, g, b, a);
        ct.transColorValue = IM_COL32(r, g, b, 100);
    }

    void loadBandPlan(std::string path) {
        BandPlan_t plan;
        try {
            std::ifstream file(path.c_str());
            json data;
            file >> data;
            file.close();
            plan = data.get<BandPlan_t>();
        }
        catch (const std::exception& e) {
            flog::error("Could not load band plan {0}: {1}", path, e.what());
            return;
        }
        if (bandplans.find(plan.name) != bandplans.end()) {
            flog::error("Duplicate band plan name ({0}), not loading.", plan.name);
            return;
        }
        bandplans[plan.name] = plan;
        bandplanNames.push_back(plan.name);
        generateTxt();
    }

    void loadFromDir(std::string path) {
        if (!std::filesystem::exists(path)) {
            flog::error("Band Plan directory does not exist");
            return;
        }
        if (!std::filesystem::is_directory(path)) {
            flog::error("Band Plan directory isn't a directory...");
            return;
        }
        bandplans.clear();
        bandplanNames.clear();
        std::vector<std::filesystem::path> files;
        for (const auto& file : std::filesystem::directory_iterator(path)) { files.push_back(file.path()); }
        std::sort(files.begin(), files.end());   // the same order on every system
        for (const auto& file : files) {
            std::string path = file.generic_string();
            if (file.extension().generic_string() != ".json") {
                continue;
            }
            loadBandPlan(path);
        }
    }

    // Colours for every type the plans use; the config's "bandColors" can override any of them
    static const std::map<std::string, std::string> defaultColors = {
        { "amateur", "#FF0000FF" }, { "aviation", "#00FF00FF" }, { "broadcast", "#0000FFFF" }, { "marine", "#00FFFFFF" },
        { "military", "#FFFF00FF" }, { "satellite", "#FF8C00FF" }, { "ism", "#C080FFFF" }, { "land_mobile", "#FF60C0FF" },
        { "navigation", "#80FF80FF" }, { "utility", "#A0A0A0FF" }, { "weather", "#60C0FFFF" }, { "time", "#FFFFFFFF" },
        { "space", "#FFB060FF" }, { "cellular", "#808080FF" }, { "radio_astronomy", "#FF80FFFF" },
        // Amateur segments and markers
        { "cw", "#FFD040FF" }, { "ssb", "#FF7040FF" }, { "digital", "#40E0D0FF" }, { "fm", "#FF4090FF" },
        { "repeater", "#E040FFFF" }, { "beacon", "#FFFF80FF" }, { "all_modes", "#FF4040FF" }, { "atv", "#B0B0FFFF" },
        { "calling", "#FFFFFFFF" }, { "emergency", "#FF2020FF" }, { "data", "#40C0FFFF" },
    };

    void loadColorTable(json table) {
        colorTable.clear();
        for (auto& [k, v] : defaultColors) {
            BandPlanColor_t c;
            from_json(json(v), c);
            colorTable[k] = c;
        }
        try {
            for (auto& [k, v] : table.get<std::map<std::string, BandPlanColor_t>>()) { colorTable[k] = v; }
        }
        catch (const std::exception& e) {
            flog::error("Bad band plan colour table: {0}", e.what());
        }
    }

    BandPlanColor_t colorFor(const std::string& type) {
        auto it = colorTable.find(type);
        if (it != colorTable.end()) { return it->second; }
        return BandPlanColor_t{ IM_COL32(255, 255, 255, 255), IM_COL32(255, 255, 255, 100) };
    }

    int demodIndex(const std::string& mode) {
        static const char* names[] = { "NFM", "WFM", "AM", "DSB", "USB", "CW", "LSB", "RAW" };
        for (int i = 0; i < 8; i++) {
            if (mode == names[i]) { return i; }
        }
        return -1;
    }

    const char* regionNames[] = { "All regions", "IARU Region 1", "IARU Region 2", "IARU Region 3", nullptr };

    int regionIndex(const std::string& region) {
        for (int i = 1; regionNames[i]; i++) {
            if (region == regionNames[i]) { return i; }
        }
        return 0;
    }
};