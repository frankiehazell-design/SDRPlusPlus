#pragma once
#include <string>
#include <vector>
#include <map>
#include <module.h>

class Menu {
public:
    Menu();

    struct MenuOption_t {
        std::string name;
        bool open;
    };

    struct MenuItem_t {
        void (*drawHandler)(void* ctx);
        void* ctx;
        ModuleManager::Instance* inst;
    };

    void registerEntry(std::string name, void (*drawHandler)(void* ctx), void* ctx = NULL, ModuleManager::Instance* inst = NULL);
    void removeEntry(std::string name);
    bool hasEntry(const std::string& name) const { return items.find(name) != items.end(); }
    void focusPanel(const std::string& name);
    bool draw(bool updateStates);

    std::vector<MenuOption_t> order;

    bool locked = false;

private:
    enum Section { Radio, Tools, Settings };
    static Section sectionFor(const std::string& name);
    bool drawNavigation();

    std::map<std::string, MenuItem_t> items;
    Section section = Radio;
    char search[128] = {};
    std::string requestedPanel;
};
