#ifdef _WIN32
#include "sw_bridge/ComDispatch.hpp"

#include <sstream>

namespace bto {

std::wstring utf8ToWide(const std::string& s) {
    if (s.empty()) return {};
    int len = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), nullptr, 0);
    if (len <= 0) return {};
    std::wstring w(static_cast<size_t>(len), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), static_cast<int>(s.size()), w.data(), len);
    return w;
}

std::string wideToUtf8(const std::wstring& w) {
    if (w.empty()) return {};
    int len = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    if (len <= 0) return {};
    std::string s(static_cast<size_t>(len), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), static_cast<int>(w.size()), s.data(), len, nullptr, nullptr);
    return s;
}

ComScope::ComScope() {
    HRESULT hr = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    if (SUCCEEDED(hr)) {
        ok_ = true;
        shouldUninit_ = true;
    } else if (hr == RPC_E_CHANGED_MODE) {
        ok_ = true;
        shouldUninit_ = false;
    }
}

ComScope::~ComScope() {
    if (shouldUninit_) {
        CoUninitialize();
    }
}

ComVariant ComVariant::fromInt(long val) {
    ComVariant cv;
    cv.v_.vt = VT_I4;
    cv.v_.lVal = val;
    return cv;
}

ComVariant ComVariant::fromDouble(double val) {
    ComVariant cv;
    cv.v_.vt = VT_R8;
    cv.v_.dblVal = val;
    return cv;
}

ComVariant ComVariant::fromBool(bool val) {
    ComVariant cv;
    cv.v_.vt = VT_BOOL;
    cv.v_.boolVal = val ? VARIANT_TRUE : VARIANT_FALSE;
    return cv;
}

ComVariant ComVariant::fromString(const std::wstring& s) {
    ComVariant cv;
    cv.v_.vt = VT_BSTR;
    cv.v_.bstrVal = SysAllocStringLen(s.c_str(), static_cast<UINT>(s.size()));
    return cv;
}

ComVariant ComVariant::fromUtf8(const std::string& s) {
    return fromString(utf8ToWide(s));
}

ComVariant ComVariant::fromByRefLong(long* ptr) {
    ComVariant cv;
    cv.v_.vt = VT_BYREF | VT_I4;
    cv.v_.plVal = ptr;
    return cv;
}

ComVariant ComVariant::fromByRefBstr(BSTR* ptr) {
    ComVariant cv;
    cv.v_.vt = VT_BYREF | VT_BSTR;
    cv.v_.pbstrVal = ptr;
    return cv;
}

ComVariant ComVariant::fromDispatch(IDispatch* ptr) {
    ComVariant cv;
    cv.v_.vt = VT_DISPATCH;
    cv.v_.pdispVal = ptr;
    if (ptr) ptr->AddRef();
    return cv;
}

ComVariant ComVariant::fromDoubleArray(const std::vector<double>& vals) {
    ComVariant cv;
    SAFEARRAYBOUND bound{};
    bound.lLbound = 0;
    bound.cElements = static_cast<ULONG>(vals.size());
    SAFEARRAY* sa = SafeArrayCreate(VT_R8, 1, &bound);
    if (sa) {
        for (LONG i = 0; i < static_cast<LONG>(vals.size()); ++i) {
            double v = vals[static_cast<size_t>(i)];
            SafeArrayPutElement(sa, &i, &v);
        }
        cv.v_.vt = VT_ARRAY | VT_R8;
        cv.v_.parray = sa;
    }
    return cv;
}

IDispatch* ComVariant::asDispatchAddRef() const {
    if (v_.vt == VT_DISPATCH && v_.pdispVal) {
        v_.pdispVal->AddRef();
        return v_.pdispVal;
    }
    return nullptr;
}

long ComVariant::asLong(long fallback) const {
    if (v_.vt == VT_I4) return v_.lVal;
    if (v_.vt == VT_I2) return v_.iVal;
    if (v_.vt == VT_BOOL) return v_.boolVal == VARIANT_TRUE ? 1 : 0;
    VARIANT tmp;
    VariantInit(&tmp);
    if (SUCCEEDED(VariantChangeType(&tmp, const_cast<VARIANT*>(&v_), 0, VT_I4))) {
        long r = tmp.lVal;
        VariantClear(&tmp);
        return r;
    }
    return fallback;
}

double ComVariant::asDouble(double fallback) const {
    if (v_.vt == VT_R8) return v_.dblVal;
    if (v_.vt == VT_R4) return v_.fltVal;
    VARIANT tmp;
    VariantInit(&tmp);
    if (SUCCEEDED(VariantChangeType(&tmp, const_cast<VARIANT*>(&v_), 0, VT_R8))) {
        double r = tmp.dblVal;
        VariantClear(&tmp);
        return r;
    }
    return fallback;
}

std::string ComVariant::asUtf8() const {
    if (v_.vt == VT_BSTR && v_.bstrVal) {
        return wideToUtf8(std::wstring(v_.bstrVal, SysStringLen(v_.bstrVal)));
    }
    return {};
}

std::vector<double> ComVariant::asDoubleArray() const {
    std::vector<double> out;
    if ((v_.vt & VT_ARRAY) == 0 || !v_.parray) return out;
    SAFEARRAY* sa = v_.parray;
    LONG lb = 0, ub = -1;
    if (FAILED(SafeArrayGetLBound(sa, 1, &lb)) || FAILED(SafeArrayGetUBound(sa, 1, &ub))) return out;
    if (ub < lb) return out;
    out.reserve(static_cast<size_t>(ub - lb + 1));

    VARTYPE elemVt = v_.vt & VT_TYPEMASK;
    for (LONG i = lb; i <= ub; ++i) {
        if (elemVt == VT_R8) {
            double val = 0.0;
            if (SUCCEEDED(SafeArrayGetElement(sa, &i, &val))) out.push_back(val);
        } else if (elemVt == VT_VARIANT) {
            VARIANT elem;
            VariantInit(&elem);
            if (SUCCEEDED(SafeArrayGetElement(sa, &i, &elem))) {
                VARIANT dbl;
                VariantInit(&dbl);
                if (SUCCEEDED(VariantChangeType(&dbl, &elem, 0, VT_R8))) {
                    out.push_back(dbl.dblVal);
                }
                VariantClear(&dbl);
                VariantClear(&elem);
            }
        }
    }
    return out;
}

std::vector<IDispatch*> ComVariant::asDispatchArrayAddRef() const {
    std::vector<IDispatch*> out;
    if ((v_.vt & VT_ARRAY) == 0 || !v_.parray) return out;
    SAFEARRAY* sa = v_.parray;
    LONG lb = 0, ub = -1;
    if (FAILED(SafeArrayGetLBound(sa, 1, &lb)) || FAILED(SafeArrayGetUBound(sa, 1, &ub))) return out;
    if (ub < lb) return out;

    VARTYPE elemVt = v_.vt & VT_TYPEMASK;
    for (LONG i = lb; i <= ub; ++i) {
        if (elemVt == VT_DISPATCH) {
            IDispatch* d = nullptr;
            if (SUCCEEDED(SafeArrayGetElement(sa, &i, &d)) && d) {
                out.push_back(d); // SafeArrayGetElement already AddRefs interface pointers
            }
        } else if (elemVt == VT_VARIANT) {
            VARIANT elem;
            VariantInit(&elem);
            if (SUCCEEDED(SafeArrayGetElement(sa, &i, &elem))) {
                if (elem.vt == VT_DISPATCH && elem.pdispVal) {
                    elem.pdispVal->AddRef();
                    out.push_back(elem.pdispVal);
                }
                VariantClear(&elem);
            }
        }
    }
    return out;
}

ComObject::ComObject(IDispatch* ptr, bool addRef) : disp_(ptr) {
    if (disp_ && addRef) disp_->AddRef();
}

ComObject::~ComObject() {
    reset();
}

ComObject::ComObject(const ComObject& other) : disp_(other.disp_) {
    if (disp_) disp_->AddRef();
}

ComObject& ComObject::operator=(const ComObject& other) {
    if (this != &other) {
        reset();
        disp_ = other.disp_;
        if (disp_) disp_->AddRef();
    }
    return *this;
}

ComObject::ComObject(ComObject&& other) noexcept : disp_(other.disp_) {
    other.disp_ = nullptr;
}

ComObject& ComObject::operator=(ComObject&& other) noexcept {
    if (this != &other) {
        reset();
        disp_ = other.disp_;
        other.disp_ = nullptr;
    }
    return *this;
}

void ComObject::reset() {
    if (disp_) {
        disp_->Release();
        disp_ = nullptr;
    }
}

namespace {
std::string formatHresult(const wchar_t* member, HRESULT hr, const EXCEPINFO& ex) {
    std::ostringstream oss;
    oss << "COM call '" << wideToUtf8(member) << "' failed (HRESULT=0x"
        << std::hex << static_cast<unsigned long>(hr) << ")";
    if (ex.bstrDescription) {
        oss << ": " << wideToUtf8(std::wstring(ex.bstrDescription, SysStringLen(ex.bstrDescription)));
    }
    return oss.str();
}
} // namespace

bool ComObject::getProperty(const wchar_t* name, ComVariant& result, std::string& err) const {
    if (!disp_) {
        err = "Null COM object";
        return false;
    }
    LPOLESTR memberName = const_cast<LPOLESTR>(name);
    DISPID dispid = DISPID_UNKNOWN;
    HRESULT hr = disp_->GetIDsOfNames(IID_NULL, &memberName, 1, LOCALE_USER_DEFAULT, &dispid);
    if (FAILED(hr)) {
        err = "COM property not found: " + wideToUtf8(name);
        return false;
    }
    DISPPARAMS params{};
    EXCEPINFO ex{};
    UINT argErr = 0;
    ComVariant out;
    hr = disp_->Invoke(dispid, IID_NULL, LOCALE_USER_DEFAULT, DISPATCH_PROPERTYGET | DISPATCH_METHOD,
                       &params, &out.raw(), &ex, &argErr);
    if (FAILED(hr)) {
        err = formatHresult(name, hr, ex);
        if (ex.bstrSource) SysFreeString(ex.bstrSource);
        if (ex.bstrDescription) SysFreeString(ex.bstrDescription);
        if (ex.bstrHelpFile) SysFreeString(ex.bstrHelpFile);
        return false;
    }
    result = std::move(out);
    return true;
}

bool ComObject::setProperty(const wchar_t* name, const VARIANT& val, std::string& err) const {
    if (!disp_) {
        err = "Null COM object";
        return false;
    }
    LPOLESTR memberName = const_cast<LPOLESTR>(name);
    DISPID dispid = DISPID_UNKNOWN;
    HRESULT hr = disp_->GetIDsOfNames(IID_NULL, &memberName, 1, LOCALE_USER_DEFAULT, &dispid);
    if (FAILED(hr)) {
        err = "COM property not found: " + wideToUtf8(name);
        return false;
    }
    VARIANT arg = val;
    DISPID putId = DISPID_PROPERTYPUT;
    DISPPARAMS params{};
    params.rgvarg = &arg;
    params.cArgs = 1;
    params.rgdispidNamedArgs = &putId;
    params.cNamedArgs = 1;

    EXCEPINFO ex{};
    UINT argErr = 0;
    hr = disp_->Invoke(dispid, IID_NULL, LOCALE_USER_DEFAULT, DISPATCH_PROPERTYPUT,
                       &params, nullptr, &ex, &argErr);
    if (FAILED(hr)) {
        err = formatHresult(name, hr, ex);
        if (ex.bstrSource) SysFreeString(ex.bstrSource);
        if (ex.bstrDescription) SysFreeString(ex.bstrDescription);
        if (ex.bstrHelpFile) SysFreeString(ex.bstrHelpFile);
        return false;
    }
    return true;
}

bool ComObject::invoke(const wchar_t* name,
                       const std::vector<VARIANT>& argsLeftToRight,
                       ComVariant& result,
                       std::string& err) const {
    if (!disp_) {
        err = "Null COM object";
        return false;
    }
    LPOLESTR memberName = const_cast<LPOLESTR>(name);
    DISPID dispid = DISPID_UNKNOWN;
    HRESULT hr = disp_->GetIDsOfNames(IID_NULL, &memberName, 1, LOCALE_USER_DEFAULT, &dispid);
    if (FAILED(hr)) {
        err = "COM method not found: " + wideToUtf8(name);
        return false;
    }

    // IDispatch requires arguments in reverse order
    std::vector<VARIANT> rev(argsLeftToRight.rbegin(), argsLeftToRight.rend());
    DISPPARAMS params{};
    params.rgvarg = rev.empty() ? nullptr : rev.data();
    params.cArgs = static_cast<UINT>(rev.size());

    EXCEPINFO ex{};
    UINT argErr = 0;
    ComVariant out;
    hr = disp_->Invoke(dispid, IID_NULL, LOCALE_USER_DEFAULT, DISPATCH_METHOD | DISPATCH_PROPERTYGET,
                       &params, &out.raw(), &ex, &argErr);
    if (FAILED(hr)) {
        err = formatHresult(name, hr, ex);
        if (ex.bstrSource) SysFreeString(ex.bstrSource);
        if (ex.bstrDescription) SysFreeString(ex.bstrDescription);
        if (ex.bstrHelpFile) SysFreeString(ex.bstrHelpFile);
        return false;
    }
    result = std::move(out);
    return true;
}

} // namespace bto
#endif
