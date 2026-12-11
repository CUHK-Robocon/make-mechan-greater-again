#pragma once

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <oleauto.h>
#include <string>
#include <vector>

namespace bto {

// RAII wrapper for COM initialization on the current thread
class ComScope {
public:
    ComScope();
    ~ComScope();
    bool ok() const { return ok_; }
private:
    bool ok_ = false;
    bool shouldUninit_ = false;
};

// RAII wrapper around a VARIANT
class ComVariant {
public:
    ComVariant() { VariantInit(&v_); }
    ~ComVariant() { VariantClear(&v_); }

    ComVariant(const ComVariant&) = delete;
    ComVariant& operator=(const ComVariant&) = delete;

    ComVariant(ComVariant&& other) noexcept {
        v_ = other.v_;
        VariantInit(&other.v_);
    }
    ComVariant& operator=(ComVariant&& other) noexcept {
        if (this != &other) {
            VariantClear(&v_);
            v_ = other.v_;
            VariantInit(&other.v_);
        }
        return *this;
    }

    static ComVariant fromInt(long val);
    static ComVariant fromDouble(double val);
    static ComVariant fromBool(bool val);
    static ComVariant fromString(const std::wstring& s);
    static ComVariant fromUtf8(const std::string& s);
    static ComVariant fromByRefLong(long* ptr);
    static ComVariant fromByRefBstr(BSTR* ptr);
    static ComVariant fromDispatch(IDispatch* ptr);
    static ComVariant fromDoubleArray(const std::vector<double>& vals);

    VARIANT& raw() { return v_; }
    const VARIANT& raw() const { return v_; }

    bool isDispatch() const { return v_.vt == VT_DISPATCH && v_.pdispVal != nullptr; }
    IDispatch* asDispatchAddRef() const;
    long asLong(long fallback = 0) const;
    double asDouble(double fallback = 0.0) const;
    std::string asUtf8() const;
    std::vector<double> asDoubleArray() const;
    std::vector<IDispatch*> asDispatchArrayAddRef() const;

private:
    VARIANT v_{};
};

// RAII wrapper around IDispatch* with natural left-to-right argument calls
class ComObject {
public:
    ComObject() = default;
    explicit ComObject(IDispatch* ptr, bool addRef = false);
    ~ComObject();

    ComObject(const ComObject& other);
    ComObject& operator=(const ComObject& other);
    ComObject(ComObject&& other) noexcept;
    ComObject& operator=(ComObject&& other) noexcept;

    bool valid() const { return disp_ != nullptr; }
    IDispatch* get() const { return disp_; }
    void reset();

    bool getProperty(const wchar_t* name, ComVariant& result, std::string& err) const;
    bool setProperty(const wchar_t* name, const VARIANT& val, std::string& err) const;

    // Arguments passed in normal left-to-right order (reversed internally for IDispatch)
    bool invoke(const wchar_t* name,
                const std::vector<VARIANT>& argsLeftToRight,
                ComVariant& result,
                std::string& err) const;

private:
    IDispatch* disp_ = nullptr;
};

std::wstring utf8ToWide(const std::string& s);
std::string wideToUtf8(const std::wstring& w);

} // namespace bto
#endif
