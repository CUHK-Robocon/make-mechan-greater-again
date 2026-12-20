#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace bto {

enum class UiLanguage : int {
    En   = 0, // English
    ZhCN = 1, // Simplified Chinese (简体中文)
    ZhTW = 2, // Traditional Chinese (繁體中文)
    JaJP = 3  // Japanese (日本語)
};

namespace i18n {

UiLanguage currentLanguage();
void setLanguage(UiLanguage lang);

const char* languageDisplayName(UiLanguage lang);
const char* languageShortName(UiLanguage lang);
const char* languageCode(UiLanguage lang);
UiLanguage languageFromCode(const std::string& code);

// Returns localized UTF-8 string for the given English key (falls back to enKey).
const char* tr(const char* enKey);

// Collects every non-ASCII codepoint used across all 4 language tables so font atlas
// building guarantees 100% crisp glyph coverage for all UI labels and switcher options.
void appendAllTranslatedCodepoints(std::vector<uint32_t>& outCodepoints);

} // namespace i18n

inline const char* tr(const char* enKey) {
    return i18n::tr(enKey);
}

} // namespace bto
