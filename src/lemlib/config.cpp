#include <string.h>
#include "lemlib/config.hpp"

namespace {
char lower(char c) { return (c >= 'A' && c <= 'Z') ? c + ('a' - 'A') : c; }

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\r'; }

bool isNameChar(char c) {
    c = lower(c);
    return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
}

// parse a plain decimal number such as -12.5. No exponents, to avoid pulling in strtod
bool parseNumber(const char* s, float& out) {
    float sign = 1;
    if (*s == '-' || *s == '+') {
        if (*s == '-') sign = -1;
        s++;
    }
    bool digits = false;
    float value = 0;
    for (; *s >= '0' && *s <= '9'; s++) {
        value = value * 10 + (*s - '0');
        digits = true;
    }
    if (*s == '.') {
        float scale = 0.1f;
        for (s++; *s >= '0' && *s <= '9'; s++) {
            value += (*s - '0') * scale;
            scale *= 0.1f;
            digits = true;
        }
    }
    if (!digits) return false;
    // anything other than a comment after the number means the line is malformed
    while (isSpace(*s)) s++;
    if (*s != '\0' && *s != '\n' && *s != '#') return false;
    out = sign * value;
    return true;
}
} // namespace

bool lemlib::ConfigFile::load(const char* fileName) {
    loaded = false;
    text[0] = '\0';
    vex::brain::sdcard card;
    if (!card.isInserted() || !card.exists(fileName)) return false;
    if (card.size(fileName) > int32_t(MAX_SIZE)) return false;
    const int32_t length = card.loadfile(fileName, reinterpret_cast<uint8_t*>(text), MAX_SIZE);
    if (length <= 0) {
        text[0] = '\0';
        return false;
    }
    text[length] = '\0';
    loaded = true;
    return true;
}

void lemlib::ConfigFile::setText(const char* newText) {
    strncpy(text, newText, MAX_SIZE);
    text[MAX_SIZE] = '\0';
    loaded = true;
}

bool lemlib::ConfigFile::isLoaded() const { return loaded; }

bool lemlib::ConfigFile::find(const char* name, float& value) const {
    bool found = false;
    const char* line = text;
    while (*line != '\0') {
        const char* p = line;
        while (isSpace(*p)) p++;
        // compare the name at the start of the line
        const char* n = name;
        while (*n != '\0' && lower(*p) == lower(*n)) {
            p++;
            n++;
        }
        if (*n == '\0' && !isNameChar(*p)) {
            while (isSpace(*p) || *p == '=' || *p == ':') p++;
            // the last valid line with this name wins
            if (parseNumber(p, value)) found = true;
        }
        // next line
        while (*line != '\0' && *line != '\n') line++;
        if (*line == '\n') line++;
    }
    return found;
}

bool lemlib::ConfigFile::has(const char* name) const {
    float value;
    return find(name, value);
}

float lemlib::ConfigFile::get(const char* name, float fallback) const {
    float value;
    return find(name, value) ? value : fallback;
}

lemlib::ControllerSettings lemlib::ConfigFile::getController(const char* prefix, ControllerSettings s) const {
    struct Field {
            const char* suffix;
            float* value;
    };
    const Field fields[] = {
        {"_kP", &s.kP},
        {"_kI", &s.kI},
        {"_kD", &s.kD},
        {"_windup", &s.windupRange},
        {"_small_error", &s.smallError},
        {"_small_timeout", &s.smallErrorTimeout},
        {"_large_error", &s.largeError},
        {"_large_timeout", &s.largeErrorTimeout},
        {"_slew", &s.slew},
        {"_min_speed", &s.minOutput},
    };
    char name[48];
    for (const Field& field : fields) {
        strncpy(name, prefix, 24);
        name[24] = '\0';
        strcat(name, field.suffix);
        *field.value = get(name, *field.value);
    }
    return s;
}

bool lemlib::appendToFile(const char* fileName, const char* text) {
    vex::brain::sdcard card;
    if (!card.isInserted()) return false;
    const int32_t length = strlen(text);
    // appendfile takes a non-const buffer but doesn't modify it
    uint8_t* data = const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(text));
    const int32_t written = card.exists(fileName) ? card.appendfile(fileName, data, length)
                                                  : card.savefile(fileName, data, length);
    return written == length;
}
