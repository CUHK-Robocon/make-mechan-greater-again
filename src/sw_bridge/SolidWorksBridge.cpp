#include "sw_bridge/SolidWorksBridge.hpp"

#ifdef _WIN32
#include "sw_bridge/ComDispatch.hpp"
#include "core/Utf8.hpp"
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <unordered_map>

namespace bto {

namespace {

constexpr long kSwDocPART = 1;
constexpr long kSwDocASSEMBLY = 2;
constexpr long kSwSolidBody = 0;
constexpr long kSwOpenDocOptions_Silent = 1;
constexpr long kSwOpenDocOptions_ReadOnly = 2;
constexpr long kSwSaveAsCurrentVersion = 0;
constexpr long kSwSaveAsOptions_Silent = 1;
constexpr long kSwSaveAsOptions_Copy = 2;
constexpr long kSwStepAP = 354; // swUserPreferenceIntegerValue_e.swStepAP
constexpr long kSwSaveAssemblyAsPartOptions = 201; // swUserPreferenceIntegerValue_e.swSaveAssemblyAsPartOptions
constexpr long kSwSaveAsmAsPart_AllComponents = 1; // swSaveAsmAsPartOptions_e.swSaveAsmAsPart_AllComponents
constexpr long kSwComponentSuppressed = 0; // swComponentSuppressionState_e.swComponentSuppressed
constexpr long kSwComponentVisible = 1;    // swComponentVisibilityState_e.swComponentVisible
constexpr long kSwFileLoadError_FutureVersion = 8192;

std::string toLowerExt(const std::filesystem::path& p) {
    std::string ext = p.extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return ext;
}

std::string extractLeafCompName(const std::string& name2) {
    auto pos = name2.find_last_of('/');
    if (pos != std::string::npos && pos + 1 < name2.size()) {
        return name2.substr(pos + 1);
    }
    return name2;
}

std::atomic<bool> s_weLaunchedSw{false};

std::string cleanMaterialName(const std::string& raw) {
    auto pos = raw.find('|');
    if (pos != std::string::npos && pos + 1 < raw.size()) {
        return raw.substr(pos + 1);
    }
    return raw;
}

bool findSolidWorksClsid(CLSID& clsidOut, int& yearOut, bool& foundActive, ComObject& activeAppOut) {
    foundActive = false;
    yearOut = 0;

    // 1. Prefer any already-running SolidWorks instance across unversioned or 2027..2018 ProgIDs
    auto tryActive = [&](const wchar_t* progId, int y) -> bool {
        CLSID clsid{};
        if (FAILED(CLSIDFromProgID(progId, &clsid))) return false;
        IUnknown* unk = nullptr;
        if (SUCCEEDED(GetActiveObject(clsid, nullptr, &unk)) && unk) {
            IDispatch* disp = nullptr;
            HRESULT hr = unk->QueryInterface(IID_IDispatch, reinterpret_cast<void**>(&disp));
            unk->Release();
            if (SUCCEEDED(hr) && disp) {
                activeAppOut = ComObject(disp, false);
                clsidOut = clsid;
                yearOut = y;
                foundActive = true;
                return true;
            }
        }
        return false;
    };

    if (tryActive(L"SldWorks.Application", 1)) {
        return true;
    }
    for (int rev = 35; rev >= 26; --rev) {
        std::wstring pid = L"SldWorks.Application." + std::to_wstring(rev);
        if (tryActive(pid.c_str(), 1992 + rev)) {
            return true;
        }
    }

    // 2. Otherwise pick the best registered CLSID (prefer specific newest 2027..2018 or unversioned)
    for (int rev = 35; rev >= 26; --rev) {
        std::wstring pid = L"SldWorks.Application." + std::to_wstring(rev);
        CLSID clsid{};
        if (SUCCEEDED(CLSIDFromProgID(pid.c_str(), &clsid))) {
            clsidOut = clsid;
            yearOut = 1992 + rev;
            return true;
        }
    }
    if (SUCCEEDED(CLSIDFromProgID(L"SldWorks.Application", &clsidOut))) {
        yearOut = 1;
        return true;
    }
    return false;
}

int queryRunningSolidWorksYear(const ComObject& swApp) {
    ComVariant revRes;
    std::string ign;
    if (swApp.invoke(L"RevisionNumber", {}, revRes, ign)) {
        std::string revStr = revRes.asUtf8();
        if (!revStr.empty()) {
            int maj = std::atoi(revStr.c_str());
            if (maj >= 20 && maj <= 45) {
                return 1992 + maj;
            }
        }
    }
    return 0;
}

bool connectSolidWorks(ComObject& appOut, std::string& err) {
    CLSID clsid{};
    int y = 0;
    bool foundActive = false;
    if (!findSolidWorksClsid(clsid, y, foundActive, appOut)) {
        err = "SolidWorks COM ProgID is not registered on this PC (tried 2018-2027).";
        return false;
    }
    if (foundActive && appOut.valid()) {
        return true;
    }

    // Launch a persistent background SolidWorks COM instance (kept alive until MechKit closes)
    IDispatch* disp = nullptr;
    HRESULT hr = CoCreateInstance(clsid, nullptr, CLSCTX_LOCAL_SERVER, IID_IDispatch, reinterpret_cast<void**>(&disp));
    if (FAILED(hr) || !disp) {
        std::ostringstream oss;
        oss << "Failed to launch SolidWorks via COM (HRESULT=0x"
            << std::hex << static_cast<unsigned long>(hr)
            << "). If SolidWorks is running as Administrator, launch MechKit normally or close elevated SW.";
        err = oss.str();
        return false;
    }
    appOut = ComObject(disp, false);
    s_weLaunchedSw.store(true);

    ComVariant vis = ComVariant::fromBool(false);
    std::string ignoreErr;
    appOut.setProperty(L"Visible", vis.raw(), ignoreErr);
    return true;
}

// Fast 3D polyline chord simplification so SolidWorks CreateLine calls stay compact & crisp
double pointLineDist3dSq(const Vec3& p, const Vec3& a, const Vec3& b) {
    double abx = b.x - a.x, aby = b.y - a.y, abz = b.z - a.z;
    double len2 = abx * abx + aby * aby + abz * abz;
    if (len2 < 1e-12) {
        double dx = p.x - a.x, dy = p.y - a.y, dz = p.z - a.z;
        return dx * dx + dy * dy + dz * dz;
    }
    double t = ((p.x - a.x) * abx + (p.y - a.y) * aby + (p.z - a.z) * abz) / len2;
    t = std::clamp(t, 0.0, 1.0);
    double cx = a.x + t * abx - p.x;
    double cy = a.y + t * aby - p.y;
    double cz = a.z + t * abz - p.z;
    return cx * cx + cy * cy + cz * cz;
}

void dpSimplifyRange(const std::vector<Vec3>& pts, size_t i0, size_t i1, double tolSq, std::vector<uint8_t>& keep) {
    if (i1 <= i0 + 1) return;
    double maxD2 = -1.0;
    size_t bestIdx = i0;
    for (size_t i = i0 + 1; i < i1; ++i) {
        double d2 = pointLineDist3dSq(pts[i], pts[i0], pts[i1]);
        if (d2 > maxD2) {
            maxD2 = d2;
            bestIdx = i;
        }
    }
    if (maxD2 > tolSq && bestIdx > i0 && bestIdx < i1) {
        keep[bestIdx] = 1;
        dpSimplifyRange(pts, i0, bestIdx, tolSq, keep);
        dpSimplifyRange(pts, bestIdx, i1, tolSq, keep);
    }
}

std::vector<Vec3> simplifyClosedLoop3d(const std::vector<Vec3>& loop, double tolMm) {
    if (loop.size() <= 12) return loop;
    size_t anchorB = loop.size() / 2;
    std::vector<uint8_t> keep(loop.size(), 0);
    keep[0] = 1;
    keep[anchorB] = 1;
    const double tolSq = tolMm * tolMm;
    dpSimplifyRange(loop, 0, anchorB, tolSq, keep);

    // Wrap second half back to index 0
    std::vector<Vec3> tail(loop.begin() + static_cast<ptrdiff_t>(anchorB), loop.end());
    tail.push_back(loop[0]);
    std::vector<uint8_t> keepTail(tail.size(), 0);
    keepTail[0] = 1;
    keepTail.back() = 1;
    dpSimplifyRange(tail, 0, tail.size() - 1, tolSq, keepTail);
    for (size_t i = 0; i + 1 < tail.size(); ++i) {
        if (keepTail[i]) keep[anchorB + i] = 1;
    }

    std::vector<Vec3> out;
    out.reserve(loop.size());
    for (size_t i = 0; i < loop.size(); ++i) {
        if (keep[i]) out.push_back(loop[i]);
    }
    return (out.size() >= 3) ? out : loop;
}

} // namespace

bool SolidWorksBridge::isSolidWorksAvailable() {
    ComScope com;
    if (!com.ok()) return false;
    CLSID clsid{};
    int y = 0;
    bool active = false;
    ComObject app;
    return findSolidWorksClsid(clsid, y, active, app);
}

int SolidWorksBridge::detectInstalledSolidWorksYear() {
    ComScope com;
    if (!com.ok()) return 0;
    CLSID clsid{};
    int y = 0;
    bool active = false;
    ComObject app;
    if (!findSolidWorksClsid(clsid, y, active, app)) return 0;
    if (active && app.valid()) {
        int runningY = queryRunningSolidWorksYear(app);
        if (runningY > 2000) return runningY;
    }
    return y;
}

void SolidWorksBridge::shutdownBackgroundInstance() {
    if (!s_weLaunchedSw.exchange(false)) return;
    ComScope com;
    if (!com.ok()) return;
    CLSID clsid{};
    int y = 0;
    bool active = false;
    ComObject swApp;
    if (findSolidWorksClsid(clsid, y, active, swApp) && active && swApp.valid()) {
        ComVariant cntRes;
        std::string ign;
        if (swApp.invoke(L"GetDocumentCount", {}, cntRes, ign) && cntRes.asLong(1) > 0) {
            return; // Leave open if user opened docs in it
        }
        ComVariant r;
        swApp.invoke(L"ExitApp", {}, r, ign);
    }
}

bool SolidWorksBridge::exportPartToStep(const std::filesystem::path& sldprtPath,
                                        const std::filesystem::path& outputStepPath,
                                        SwExportResult& resultOut,
                                        std::string& errorOut) {
    namespace fs = std::filesystem;
    if (!fs::exists(sldprtPath)) {
        errorOut = "SolidWorks file does not exist: " + sldprtPath.string();
        return false;
    }

    ComScope com;
    if (!com.ok()) {
        errorOut = "Failed to initialize Windows COM.";
        return false;
    }

    ComObject swApp;
    if (!connectSolidWorks(swApp, errorOut)) {
        return false;
    }

    // Ensure STEP export uses AP214 so body names and attributes are retained
    {
        ComVariant pref = ComVariant::fromInt(kSwStepAP);
        ComVariant ap214 = ComVariant::fromInt(214);
        ComVariant res;
        std::string ign;
        swApp.invoke(L"SetUserPreferenceIntegerValue", {pref.raw(), ap214.raw()}, res, ign);
    }

    std::filesystem::path absPath = fs::absolute(sldprtPath);
    std::string absPathUtf8 = pathToUtf8(absPath);
    const bool isAsm = (toLowerExt(absPath) == ".sldasm");

    // Check if document is already open in SolidWorks so we don't close the user's tab
    bool alreadyOpen = false;
    ComObject modelDoc;
    {
        ComVariant pathArg = ComVariant::fromUtf8(absPathUtf8);
        ComVariant existingRes;
        std::string ign;
        if (swApp.invoke(L"GetOpenDocumentByName", {pathArg.raw()}, existingRes, ign) &&
            existingRes.isDispatch()) {
            modelDoc = ComObject(existingRes.asDispatchAddRef(), false);
            alreadyOpen = true;
        }
    }

    if (!modelDoc.valid()) {
        long openErrors = 0;
        long openWarnings = 0;
        ComVariant vPath = ComVariant::fromUtf8(absPathUtf8);
        ComVariant vType = ComVariant::fromInt(isAsm ? kSwDocASSEMBLY : kSwDocPART);
        ComVariant vOpts = ComVariant::fromInt(kSwOpenDocOptions_Silent | kSwOpenDocOptions_ReadOnly);
        ComVariant vCfg  = ComVariant::fromUtf8("");
        ComVariant vErr  = ComVariant::fromByRefLong(&openErrors);
        ComVariant vWarn = ComVariant::fromByRefLong(&openWarnings);

        ComVariant docRes;
        if (!swApp.invoke(L"OpenDoc6",
                          {vPath.raw(), vType.raw(), vOpts.raw(), vCfg.raw(), vErr.raw(), vWarn.raw()},
                          docRes, errorOut) ||
            !docRes.isDispatch()) {
            std::ostringstream oss;
            if ((openErrors & kSwFileLoadError_FutureVersion) != 0) {
                oss << "This .SLDPRT / .SLDASM was saved in a newer SolidWorks version than installed on this PC "
                    << "(Future Version error). Export it as .STEP or Parasolid .x_t first.";
            } else {
                oss << "SolidWorks OpenDoc6 failed for '" << absPathUtf8
                    << "' (swErrors=" << openErrors << ", swWarnings=" << openWarnings << ")";
                if (!errorOut.empty()) oss << " - " << errorOut;
            }
            errorOut = oss.str();
            return false;
        }
        modelDoc = ComObject(docRes.asDispatchAddRef(), false);
    }

    // Grab part/assembly title for closing later if we opened it
    std::string docTitle;
    {
        ComVariant titleRes;
        std::string ign;
        if (modelDoc.invoke(L"GetTitle", {}, titleRes, ign)) {
            docTitle = titleRes.asUtf8();
        }
    }

    resultOut = SwExportResult{};
    resultOut.exportedStepPath = fs::absolute(outputStepPath);

    if (!isAsm) {
        // Read part-level default material
        {
            BSTR dbBstr = nullptr;
            ComVariant vCfg = ComVariant::fromUtf8("");
            ComVariant vDb = ComVariant::fromByRefBstr(&dbBstr);
            ComVariant matRes;
            std::string ign;
            if (modelDoc.invoke(L"GetMaterialPropertyName2", {vCfg.raw(), vDb.raw()}, matRes, ign)) {
                resultOut.partDefaultMaterial = cleanMaterialName(matRes.asUtf8());
            }
            if (dbBstr) SysFreeString(dbBstr);
        }

        // Enumerate solid bodies via PartDoc::GetBodies2(swSolidBody, True)
        {
            ComVariant vBodyType = ComVariant::fromInt(kSwSolidBody);
            ComVariant vVisOnly  = ComVariant::fromBool(true);
            ComVariant bodiesRes;
            std::string ign;
            if (modelDoc.invoke(L"GetBodies2", {vBodyType.raw(), vVisOnly.raw()}, bodiesRes, ign)) {
                auto dispList = bodiesRes.asDispatchArrayAddRef();
                for (IDispatch* rawBody : dispList) {
                    ComObject bodyObj(rawBody, false);
                    SwBodyMeta meta;

                    ComVariant nameRes;
                    if (bodyObj.getProperty(L"Name", nameRes, ign)) {
                        meta.name = nameRes.asUtf8();
                    }

                    ComVariant vCfg = ComVariant::fromUtf8("");
                    ComVariant matRes;
                    if (bodyObj.invoke(L"GetMaterialIdName2", {vCfg.raw()}, matRes, ign)) {
                        meta.material = cleanMaterialName(matRes.asUtf8());
                    }
                    if (meta.material.empty()) {
                        meta.material = resultOut.partDefaultMaterial;
                    }

                    // GetBodyBox returns 6 doubles in meters: [xmin, ymin, zmin, xmax, ymax, zmax]
                    ComVariant boxRes;
                    if (bodyObj.invoke(L"GetBodyBox", {}, boxRes, ign)) {
                        auto arr = boxRes.asDoubleArray();
                        if (arr.size() >= 6) {
                            meta.bboxMinMm = {arr[0] * 1000.0, arr[1] * 1000.0, arr[2] * 1000.0};
                            meta.bboxMaxMm = {arr[3] * 1000.0, arr[4] * 1000.0, arr[5] * 1000.0};
                            meta.centroidMm = {
                                0.5 * (meta.bboxMinMm.x + meta.bboxMaxMm.x),
                                0.5 * (meta.bboxMinMm.y + meta.bboxMaxMm.y),
                                0.5 * (meta.bboxMinMm.z + meta.bboxMaxMm.z)
                            };
                        }
                    }

                    resultOut.bodies.push_back(std::move(meta));
                }
            }
        }
    } else {
        // Assembly metadata extraction via AssemblyDoc::GetComponents(False)
        // Cache material lookup per unique component file path to avoid redundant cross-process COM calls.
        std::unordered_map<std::string, std::string> compMatCache;
        ComVariant vTopOnly = ComVariant::fromBool(false);
        ComVariant compsRes;
        std::string ign;
        if (modelDoc.invoke(L"GetComponents", {vTopOnly.raw()}, compsRes, ign)) {
            auto compList = compsRes.asDispatchArrayAddRef();
            for (IDispatch* rawComp : compList) {
                ComObject compObj(rawComp, false);

                ComVariant supRes;
                if (compObj.invoke(L"GetSuppression2", {}, supRes, ign) &&
                    supRes.asLong(kSwComponentSuppressed + 1) == kSwComponentSuppressed) {
                    continue;
                }
                ComVariant visRes;
                if (compObj.getProperty(L"Visible", visRes, ign) &&
                    visRes.asLong(kSwComponentVisible) == 0) {
                    continue;
                }

                std::string leafName;
                ComVariant nameRes;
                if (compObj.getProperty(L"Name2", nameRes, ign)) {
                    leafName = extractLeafCompName(nameRes.asUtf8());
                }

                std::string compPathKey;
                ComVariant pathRes;
                if (compObj.invoke(L"GetPathName", {}, pathRes, ign)) {
                    compPathKey = pathRes.asUtf8();
                    std::transform(compPathKey.begin(), compPathKey.end(), compPathKey.begin(),
                                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                }

                std::string compMat;
                auto matIt = compPathKey.empty() ? compMatCache.end() : compMatCache.find(compPathKey);
                if (matIt != compMatCache.end()) {
                    compMat = matIt->second;
                } else {
                    ComVariant compDocRes;
                    if (compObj.invoke(L"GetModelDoc2", {}, compDocRes, ign) && compDocRes.isDispatch()) {
                        ComObject compDoc(compDocRes.asDispatchAddRef(), false);
                        BSTR dbBstr = nullptr;
                        ComVariant vCfg = ComVariant::fromUtf8("");
                        ComVariant vDb = ComVariant::fromByRefBstr(&dbBstr);
                        ComVariant matRes;
                        if (compDoc.invoke(L"GetMaterialPropertyName2", {vCfg.raw(), vDb.raw()}, matRes, ign)) {
                            compMat = cleanMaterialName(matRes.asUtf8());
                        }
                        if (dbBstr) SysFreeString(dbBstr);
                    }
                    if (!compPathKey.empty()) {
                        compMatCache.emplace(compPathKey, compMat);
                    }
                }

                // Read component-to-assembly transform if available (MathTransform::ArrayData)
                std::vector<double> xfData;
                ComVariant xfRes;
                if (compObj.invoke(L"GetTransform2", {}, xfRes, ign) && xfRes.isDispatch()) {
                    ComObject xfObj(xfRes.asDispatchAddRef(), false);
                    ComVariant arrRes;
                    if (xfObj.getProperty(L"ArrayData", arrRes, ign)) {
                        xfData = arrRes.asDoubleArray();
                    }
                }

                bool emittedPerBody = false;
                ComVariant vBT = ComVariant::fromInt(kSwSolidBody);
                ComVariant bodiesRes;
                if (xfData.size() >= 12 &&
                    compObj.invoke(L"GetBodies2", {vBT.raw()}, bodiesRes, ign)) {
                    auto bList = bodiesRes.asDispatchArrayAddRef();
                    if (bList.size() > 1) {
                        double sc = (xfData.size() > 12 && xfData[12] > 1e-9) ? xfData[12] : 1.0;
                        auto xformPtMm = [&](double x, double y, double z) -> Vec3 {
                            double rx = (xfData[0] * x + xfData[3] * y + xfData[6] * z) * sc + xfData[9];
                            double ry = (xfData[1] * x + xfData[4] * y + xfData[7] * z) * sc + xfData[10];
                            double rz = (xfData[2] * x + xfData[5] * y + xfData[8] * z) * sc + xfData[11];
                            return {rx * 1000.0, ry * 1000.0, rz * 1000.0};
                        };

                        for (IDispatch* rawB : bList) {
                            ComObject bObj(rawB, false);
                            SwBodyMeta meta;
                            std::string bName;
                            ComVariant bnRes;
                            if (bObj.getProperty(L"Name", bnRes, ign)) bName = bnRes.asUtf8();
                            meta.name = leafName.empty() ? bName
                                                         : (bName.empty() ? leafName : (leafName + "_" + bName));
                            meta.material = compMat;
                            ComVariant boxRes;
                            if (bObj.invoke(L"GetBodyBox", {}, boxRes, ign)) {
                                auto arr = boxRes.asDoubleArray();
                                if (arr.size() >= 6) {
                                    Vec3 mn{1e18, 1e18, 1e18}, mx{-1e18, -1e18, -1e18};
                                    for (int ix = 0; ix < 2; ++ix) {
                                        for (int iy = 0; iy < 2; ++iy) {
                                            for (int iz = 0; iz < 2; ++iz) {
                                                Vec3 p = xformPtMm(ix ? arr[3] : arr[0],
                                                                   iy ? arr[4] : arr[1],
                                                                   iz ? arr[5] : arr[2]);
                                                mn.x = std::min(mn.x, p.x); mn.y = std::min(mn.y, p.y); mn.z = std::min(mn.z, p.z);
                                                mx.x = std::max(mx.x, p.x); mx.y = std::max(mx.y, p.y); mx.z = std::max(mx.z, p.z);
                                            }
                                        }
                                    }
                                    meta.bboxMinMm = mn;
                                    meta.bboxMaxMm = mx;
                                    meta.centroidMm = {0.5 * (mn.x + mx.x), 0.5 * (mn.y + mx.y), 0.5 * (mn.z + mx.z)};
                                }
                            }
                            resultOut.bodies.push_back(std::move(meta));
                        }
                        emittedPerBody = true;
                    } else {
                        for (IDispatch* rawB : bList) rawB->Release();
                    }
                }

                if (!emittedPerBody) {
                    ComVariant vIncAssy = ComVariant::fromBool(false);
                    ComVariant vIncRef  = ComVariant::fromBool(false);
                    ComVariant boxRes;
                    if (compObj.invoke(L"GetBox", {vIncAssy.raw(), vIncRef.raw()}, boxRes, ign)) {
                        auto arr = boxRes.asDoubleArray();
                        if (arr.size() >= 6) {
                            SwBodyMeta meta;
                            meta.name = leafName;
                            meta.material = compMat;
                            meta.bboxMinMm = {arr[0] * 1000.0, arr[1] * 1000.0, arr[2] * 1000.0};
                            meta.bboxMaxMm = {arr[3] * 1000.0, arr[4] * 1000.0, arr[5] * 1000.0};
                            meta.centroidMm = {
                                0.5 * (meta.bboxMinMm.x + meta.bboxMaxMm.x),
                                0.5 * (meta.bboxMinMm.y + meta.bboxMaxMm.y),
                                0.5 * (meta.bboxMinMm.z + meta.bboxMaxMm.z)
                            };
                            resultOut.bodies.push_back(std::move(meta));
                        }
                    }
                }
            }
        }
    }

    // Ensure output directory exists and export STEP copy
    fs::create_directories(resultOut.exportedStepPath.parent_path());
    if (fs::exists(resultOut.exportedStepPath)) {
        fs::remove(resultOut.exportedStepPath);
    }

    bool saveOk = false;
    {
        ComVariant vOut = ComVariant::fromUtf8(resultOut.exportedStepPath.string());
        ComVariant vVer = ComVariant::fromInt(kSwSaveAsCurrentVersion);
        ComVariant vOpt = ComVariant::fromInt(kSwSaveAsOptions_Silent | kSwSaveAsOptions_Copy);
        ComVariant saveRes;
        std::string saveErr;
        if (modelDoc.invoke(L"SaveAs3", {vOut.raw(), vVer.raw(), vOpt.raw()}, saveRes, saveErr)) {
            long rc = saveRes.asLong(-1);
            saveOk = (rc == 0) && fs::exists(resultOut.exportedStepPath);
            if (!saveOk) {
                errorOut = "SolidWorks SaveAs3 returned error code " + std::to_string(rc);
            }
        } else {
            errorOut = "SolidWorks SaveAs3 call failed: " + saveErr;
        }
    }

    if (!alreadyOpen && !docTitle.empty()) {
        ComVariant vTitle = ComVariant::fromUtf8(docTitle);
        ComVariant res;
        std::string ign;
        swApp.invoke(L"CloseDoc", {vTitle.raw()}, res, ign);
    }

    return saveOk;
}

bool SolidWorksBridge::exportOptimizedSldprt(const std::filesystem::path& originalSldprtPath,
                                             const std::filesystem::path& outputSldprtPath,
                                             const std::vector<SwBoardCutSpec>& boardCuts,
                                             std::string& errorOut,
                                             const SwExportOptions& opts,
                                             std::filesystem::path* outPrevVersionPath,
                                             std::filesystem::path* outParasolidPath) {
    if (outPrevVersionPath) outPrevVersionPath->clear();
    if (outParasolidPath) outParasolidPath->clear();
    namespace fs = std::filesystem;
    if (!fs::exists(originalSldprtPath)) {
        errorOut = "Original .SLDPRT / .SLDASM not found: " + originalSldprtPath.string();
        return false;
    }
    if (boardCuts.empty()) {
        errorOut = "No board cutout specs provided.";
        return false;
    }

    const bool isAsm = (toLowerExt(originalSldprtPath) == ".sldasm");
    ComScope com;
    if (!com.ok()) {
        errorOut = "Failed to initialize Windows COM.";
        return false;
    }

    ComObject swApp;
    if (!connectSolidWorks(swApp, errorOut)) {
        return false;
    }
    const int swYear = queryRunningSolidWorksYear(swApp);

    // Never overwrite the original file: copy .SLDPRT or convert .SLDASM -> multi-body .SLDPRT first
    try {
        fs::create_directories(outputSldprtPath.parent_path());
        if (isAsm) {
            std::error_code ec;
            if (fs::exists(outputSldprtPath, ec)) {
                fs::remove(outputSldprtPath, ec);
            }
        } else {
            fs::copy_file(originalSldprtPath, outputSldprtPath, fs::copy_options::overwrite_existing);
            // Clear read-only attribute if present on the copied file
            fs::permissions(outputSldprtPath, fs::perms::owner_write, fs::perm_options::add);
        }
    } catch (const std::exception& e) {
        errorOut = std::string("Failed preparing output .SLDPRT: ") + e.what();
        return false;
    }

    if (isAsm) {
        std::string absAsm = pathToUtf8(fs::absolute(originalSldprtPath));
        std::string absOutPart = pathToUtf8(fs::absolute(outputSldprtPath));
        bool asmAlreadyOpen = false;
        ComObject asmDoc;
        std::string ignAsm;
        {
            ComVariant vAsmPath = ComVariant::fromUtf8(absAsm);
            ComVariant existingRes;
            if (swApp.invoke(L"GetOpenDocumentByName", {vAsmPath.raw()}, existingRes, ignAsm) &&
                existingRes.isDispatch()) {
                asmDoc = ComObject(existingRes.asDispatchAddRef(), false);
                asmAlreadyOpen = true;
            }
        }
        if (!asmDoc.valid()) {
            long openErr = 0, openWarn = 0;
            ComVariant vPath = ComVariant::fromUtf8(absAsm);
            ComVariant vType = ComVariant::fromInt(kSwDocASSEMBLY);
            ComVariant vOpts = ComVariant::fromInt(kSwOpenDocOptions_Silent | kSwOpenDocOptions_ReadOnly);
            ComVariant vCfg  = ComVariant::fromUtf8("");
            ComVariant vErr  = ComVariant::fromByRefLong(&openErr);
            ComVariant vWarn = ComVariant::fromByRefLong(&openWarn);
            ComVariant docRes;
            if (!swApp.invoke(L"OpenDoc6",
                              {vPath.raw(), vType.raw(), vOpts.raw(), vCfg.raw(), vErr.raw(), vWarn.raw()},
                              docRes, errorOut) || !docRes.isDispatch()) {
                if ((openErr & kSwFileLoadError_FutureVersion) != 0) {
                    errorOut = "Source .SLDASM is a Future Version for this SolidWorks install.";
                } else {
                    errorOut = "SolidWorks failed to open source .SLDASM: " + errorOut;
                }
                return false;
            }
            asmDoc = ComObject(docRes.asDispatchAddRef(), false);
        }

        std::string asmTitle;
        {
            ComVariant tRes;
            if (asmDoc.invoke(L"GetTitle", {}, tRes, ignAsm)) asmTitle = tRes.asUtf8();
        }

        // Save assembly as multi-body .SLDPRT containing all components, restoring previous preference afterward
        ComVariant vPref = ComVariant::fromInt(kSwSaveAssemblyAsPartOptions);
        ComVariant prevPrefRes;
        bool hadPrevPref = swApp.invoke(L"GetUserPreferenceIntegerValue", {vPref.raw()}, prevPrefRes, ignAsm);
        long prevPrefVal = hadPrevPref ? prevPrefRes.asLong(kSwSaveAsmAsPart_AllComponents) : kSwSaveAsmAsPart_AllComponents;
        {
            ComVariant vAllComps = ComVariant::fromInt(kSwSaveAsmAsPart_AllComponents);
            ComVariant r;
            swApp.invoke(L"SetUserPreferenceIntegerValue", {vPref.raw(), vAllComps.raw()}, r, ignAsm);
        }

        ComVariant vOutP = ComVariant::fromUtf8(absOutPart);
        ComVariant vVer = ComVariant::fromInt(kSwSaveAsCurrentVersion);
        ComVariant vOpts = ComVariant::fromInt(kSwSaveAsOptions_Silent | kSwSaveAsOptions_Copy);
        ComVariant saveRes;
        std::string saveErr;
        bool convOk = asmDoc.invoke(L"SaveAs3", {vOutP.raw(), vVer.raw(), vOpts.raw()}, saveRes, saveErr) &&
                      saveRes.asLong(-1) == 0 && fs::exists(outputSldprtPath);

        if (hadPrevPref) {
            ComVariant vRestore = ComVariant::fromInt(prevPrefVal);
            ComVariant r;
            swApp.invoke(L"SetUserPreferenceIntegerValue", {vPref.raw(), vRestore.raw()}, r, ignAsm);
        }
        if (!asmAlreadyOpen && !asmTitle.empty()) {
            ComVariant vt = ComVariant::fromUtf8(asmTitle);
            ComVariant r;
            swApp.invoke(L"CloseDoc", {vt.raw()}, r, ignAsm);
        }
        if (!convOk) {
            errorOut = "SolidWorks failed converting .SLDASM to .SLDPRT: " + saveErr;
            return false;
        }
    }

    // Open copied .SLDPRT (writable)
    std::string absOut = fs::absolute(outputSldprtPath).string();
    long openErr = 0, openWarn = 0;
    ComVariant vPath = ComVariant::fromUtf8(absOut);
    ComVariant vType = ComVariant::fromInt(kSwDocPART);
    ComVariant vOpts = ComVariant::fromInt(kSwOpenDocOptions_Silent);
    ComVariant vCfg  = ComVariant::fromUtf8("");
    ComVariant vErr  = ComVariant::fromByRefLong(&openErr);
    ComVariant vWarn = ComVariant::fromByRefLong(&openWarn);

    ComVariant docRes;
    if (!swApp.invoke(L"OpenDoc6",
                      {vPath.raw(), vType.raw(), vOpts.raw(), vCfg.raw(), vErr.raw(), vWarn.raw()},
                      docRes, errorOut) || !docRes.isDispatch()) {
        if ((openErr & kSwFileLoadError_FutureVersion) != 0) {
            errorOut = "Source .SLDPRT is a Future Version for this SolidWorks install (saved in newer SW).";
        } else {
            errorOut = "SolidWorks failed to open copied .SLDPRT: " + errorOut;
        }
        return false;
    }
    ComObject modelDoc(docRes.asDispatchAddRef(), false);

    std::string docTitle;
    {
        ComVariant tRes;
        std::string ign;
        if (modelDoc.invoke(L"GetTitle", {}, tRes, ign)) docTitle = tRes.asUtf8();
    }

    auto closeCopiedDoc = [&]() {
        if (!docTitle.empty()) {
            ComVariant vt = ComVariant::fromUtf8(docTitle);
            ComVariant r;
            std::string ign;
            swApp.invoke(L"CloseDoc", {vt.raw()}, r, ign);
        }
    };

    ComVariant mathRes, skMgrRes, featMgrRes, selMgrRes;
    std::string ign;
    if (!swApp.invoke(L"GetMathUtility", {}, mathRes, errorOut) || !mathRes.isDispatch() ||
        !modelDoc.getProperty(L"SketchManager", skMgrRes, errorOut) || !skMgrRes.isDispatch() ||
        !modelDoc.getProperty(L"FeatureManager", featMgrRes, errorOut) || !featMgrRes.isDispatch() ||
        !modelDoc.getProperty(L"SelectionManager", selMgrRes, errorOut) || !selMgrRes.isDispatch()) {
        closeCopiedDoc();
        return false;
    }

    ComObject mathUtil(mathRes.asDispatchAddRef(), false);
    ComObject skMgr(skMgrRes.asDispatchAddRef(), false);
    ComObject featMgr(featMgrRes.asDispatchAddRef(), false);
    ComObject selMgr(selMgrRes.asDispatchAddRef(), false);

    // Freeze SolidWorks FeatureManager tree & viewport repaints during automated sketch/cut creation
    ComObject activeViewObj;
    {
        ComVariant viewRes;
        if (modelDoc.getProperty(L"ActiveView", viewRes, ign) && viewRes.isDispatch()) {
            activeViewObj = ComObject(viewRes.asDispatchAddRef(), false);
        }
        ComVariant vFalseFreeze = ComVariant::fromBool(false);
        featMgr.setProperty(L"EnableFeatureTree", vFalseFreeze.raw(), ign);
        featMgr.setProperty(L"EnableFeatureTreeWindow", vFalseFreeze.raw(), ign);
        if (activeViewObj.valid()) {
            activeViewObj.setProperty(L"EnableGraphicsUpdate", vFalseFreeze.raw(), ign);
        }
    }
    auto restoreSwUi = [&]() {
        ComVariant vTrueRestore = ComVariant::fromBool(true);
        featMgr.setProperty(L"EnableFeatureTree", vTrueRestore.raw(), ign);
        featMgr.setProperty(L"EnableFeatureTreeWindow", vTrueRestore.raw(), ign);
        if (activeViewObj.valid()) {
            activeViewObj.setProperty(L"EnableGraphicsUpdate", vTrueRestore.raw(), ign);
        }
    };

    int boardsCutSuccess = 0;
    int sketchesAdded = 0;

    for (const auto& spec : boardCuts) {
        if (spec.cutoutLoops3dMm.empty()) continue;

        // 1. Locate target Body2 in the copied part
        ComVariant vBT = ComVariant::fromInt(kSwSolidBody);
        ComVariant vVis = ComVariant::fromBool(true);
        ComVariant bodiesRes;
        if (!modelDoc.invoke(L"GetBodies2", {vBT.raw(), vVis.raw()}, bodiesRes, ign)) continue;
        auto dispList = bodiesRes.asDispatchArrayAddRef();

        ComObject targetBody;
        double bestCentroidDist = 1e18;
        for (IDispatch* rawB : dispList) {
            ComObject bObj(rawB, false);
            ComVariant nRes;
            std::string bName;
            if (bObj.getProperty(L"Name", nRes, ign)) bName = nRes.asUtf8();

            if (!spec.bodyName.empty() && bName == spec.bodyName) {
                targetBody = bObj;
                break;
            }
            ComVariant dArg = ComVariant::fromDouble(1.0);
            ComVariant mRes;
            if (bObj.invoke(L"GetMassProperties", {dArg.raw()}, mRes, ign)) {
                auto mp = mRes.asDoubleArray();
                if (mp.size() >= 3) {
                    double dx = mp[0] * 1000.0 - spec.centroidMm.x;
                    double dy = mp[1] * 1000.0 - spec.centroidMm.y;
                    double dz = mp[2] * 1000.0 - spec.centroidMm.z;
                    double d = std::sqrt(dx * dx + dy * dy + dz * dz);
                    if (d < bestCentroidDist && d < 10.0) {
                        bestCentroidDist = d;
                        targetBody = bObj;
                    }
                }
            }
        }
        if (!targetBody.valid()) continue;

        // 2. Find both opposing planar faces parallel to spec.planeNormal (top + bottom for 2.5D double-sided)
        ComVariant facesRes;
        if (!targetBody.invoke(L"GetFaces", {}, facesRes, ign)) continue;
        auto faceDisps = facesRes.asDispatchArrayAddRef();

        ComObject posFace, negFace;
        double bestPosArea = -1.0, bestNegArea = -1.0;
        for (IDispatch* rawF : faceDisps) {
            ComObject fObj(rawF, false);
            ComVariant surfRes;
            if (!fObj.invoke(L"GetSurface", {}, surfRes, ign) || !surfRes.isDispatch()) continue;
            ComObject surfObj(surfRes.asDispatchAddRef(), false);
            ComVariant isPlnRes;
            if (!surfObj.invoke(L"IsPlane", {}, isPlnRes, ign) || isPlnRes.asLong(0) == 0) continue;

            ComVariant normRes;
            if (!fObj.getProperty(L"Normal", normRes, ign)) continue;
            auto nArr = normRes.asDoubleArray();
            if (nArr.size() < 3) continue;
            double signedDot = nArr[0] * spec.planeNormal.x +
                               nArr[1] * spec.planeNormal.y +
                               nArr[2] * spec.planeNormal.z;
            if (std::abs(signedDot) < 0.985) continue;

            ComVariant areaRes;
            double area = 0.0;
            if (fObj.invoke(L"GetArea", {}, areaRes, ign)) area = areaRes.asDouble(0.0);
            if (signedDot > 0.0 && area > bestPosArea) {
                bestPosArea = area;
                posFace = fObj;
            } else if (signedDot < 0.0 && area > bestNegArea) {
                bestNegArea = area;
                negFace = fObj;
            }
        }
        if (!posFace.valid() && negFace.valid()) posFace = negFace;
        if (!posFace.valid()) continue;

        auto sketchAndCutFace = [&](ComObject& face, bool isBlind, double depthMm) {
            ComVariant vAll = ComVariant::fromBool(true);
            ComVariant r;
            modelDoc.invoke(L"ClearSelection2", {vAll.raw()}, r, ign);

            ComVariant vAppend = ComVariant::fromBool(false);
            ComVariant vNullDisp = ComVariant::fromDispatch(nullptr);
            ComVariant selRes;
            if (!face.invoke(L"Select4", {vAppend.raw(), vNullDisp.raw()}, selRes, ign)) return;

            ComVariant vUpdate = ComVariant::fromBool(true);
            skMgr.invoke(L"InsertSketch", {vUpdate.raw()}, r, ign);

            ComVariant vTrue = ComVariant::fromBool(true);
            ComVariant vFalse = ComVariant::fromBool(false);
            skMgr.setProperty(L"AddToDB", vTrue.raw(), ign);
            skMgr.setProperty(L"DisplayWhenAdded", vFalse.raw(), ign);

            ComVariant activeSkRes;
            if (!skMgr.getProperty(L"ActiveSketch", activeSkRes, ign) || !activeSkRes.isDispatch()) {
                skMgr.setProperty(L"AddToDB", vFalse.raw(), ign);
                skMgr.setProperty(L"DisplayWhenAdded", vTrue.raw(), ign);
                return;
            }
            ComObject activeSk(activeSkRes.asDispatchAddRef(), false);

            ComVariant xfRes;
            if (!activeSk.getProperty(L"ModelToSketchTransform", xfRes, ign) || !xfRes.isDispatch()) {
                skMgr.setProperty(L"AddToDB", vFalse.raw(), ign);
                skMgr.setProperty(L"DisplayWhenAdded", vTrue.raw(), ign);
                skMgr.invoke(L"InsertSketch", {vTrue.raw()}, r, ign);
                return;
            }
            ComObject modelToSketch(xfRes.asDispatchAddRef(), false);

            auto toSketchMetersCom = [&](const Vec3& pMm, double& sx, double& sy) -> bool {
                ComVariant arr = ComVariant::fromDoubleArray({pMm.x * 0.001, pMm.y * 0.001, pMm.z * 0.001});
                ComVariant ptRes;
                if (!mathUtil.invoke(L"CreatePoint", {arr.raw()}, ptRes, ign) || !ptRes.isDispatch()) return false;
                ComObject ptObj(ptRes.asDispatchAddRef(), false);
                ComVariant xfArg = ComVariant::fromDispatch(modelToSketch.get());
                ComVariant skPtRes;
                if (!ptObj.invoke(L"MultiplyTransform", {xfArg.raw()}, skPtRes, ign) || !skPtRes.isDispatch()) return false;
                ComObject skPtObj(skPtRes.asDispatchAddRef(), false);
                ComVariant coordsRes;
                if (!skPtObj.getProperty(L"ArrayData", coordsRes, ign)) return false;
                auto c = coordsRes.asDoubleArray();
                if (c.size() < 2) return false;
                sx = c[0];
                sy = c[1];
                return true;
            };

            // Read ModelToSketchTransform matrix once in C++ and calibrate against 2 points
            // so 100s of cutout vertices transform with zero cross-process COM calls!
            std::vector<double> mat16;
            {
                ComVariant mRes;
                if (modelToSketch.getProperty(L"ArrayData", mRes, ign)) {
                    mat16 = mRes.asDoubleArray();
                }
            }
            enum class XfConvention { Uncalibrated, RowVec, ColVec, ComFallback };
            XfConvention xfConv = XfConvention::ComFallback;
            if (mat16.size() >= 13) {
                auto evalConv = [&](XfConvention c, const Vec3& pMm, double& sx, double& sy) {
                    double px = pMm.x * 0.001, py = pMm.y * 0.001, pz = pMm.z * 0.001;
                    double sc = (std::abs(mat16[12]) > 1e-6) ? mat16[12] : 1.0;
                    if (c == XfConvention::RowVec) {
                        sx = (mat16[0] * px + mat16[3] * py + mat16[6] * pz + mat16[9]) * sc;
                        sy = (mat16[1] * px + mat16[4] * py + mat16[7] * pz + mat16[10]) * sc;
                    } else {
                        sx = (mat16[0] * px + mat16[1] * py + mat16[2] * pz + mat16[9]) * sc;
                        sy = (mat16[3] * px + mat16[4] * py + mat16[5] * pz + mat16[10]) * sc;
                    }
                };
                Vec3 calA{0.0, 0.0, 0.0};
                if (!spec.cutoutLoops3dMm.empty() && !spec.cutoutLoops3dMm.front().empty()) {
                    calA = spec.cutoutLoops3dMm.front().front();
                }
                Vec3 calB{calA.x + 10.0, calA.y + 15.0, calA.z + 5.0};
                double comAx = 0, comAy = 0, comBx = 0, comBy = 0;
                if (toSketchMetersCom(calA, comAx, comAy) && toSketchMetersCom(calB, comBx, comBy)) {
                    double rAx, rAy, rBx, rBy, cAx, cAy, cBx, cBy;
                    evalConv(XfConvention::RowVec, calA, rAx, rAy);
                    evalConv(XfConvention::RowVec, calB, rBx, rBy);
                    evalConv(XfConvention::ColVec, calA, cAx, cAy);
                    evalConv(XfConvention::ColVec, calB, cBx, cBy);
                    double errRow = std::max(std::hypot(rAx - comAx, rAy - comAy), std::hypot(rBx - comBx, rBy - comBy));
                    double errCol = std::max(std::hypot(cAx - comAx, cAy - comAy), std::hypot(cBx - comBx, cBy - comBy));
                    if (errRow < 1e-7 && errRow <= errCol) xfConv = XfConvention::RowVec;
                    else if (errCol < 1e-7) xfConv = XfConvention::ColVec;
                }
            }

            auto toSketchMeters = [&](const Vec3& pMm, double& sx, double& sy) -> bool {
                if (xfConv == XfConvention::RowVec) {
                    double px = pMm.x * 0.001, py = pMm.y * 0.001, pz = pMm.z * 0.001;
                    double sc = (std::abs(mat16[12]) > 1e-6) ? mat16[12] : 1.0;
                    sx = (mat16[0] * px + mat16[3] * py + mat16[6] * pz + mat16[9]) * sc;
                    sy = (mat16[1] * px + mat16[4] * py + mat16[7] * pz + mat16[10]) * sc;
                    return true;
                }
                if (xfConv == XfConvention::ColVec) {
                    double px = pMm.x * 0.001, py = pMm.y * 0.001, pz = pMm.z * 0.001;
                    double sc = (std::abs(mat16[12]) > 1e-6) ? mat16[12] : 1.0;
                    sx = (mat16[0] * px + mat16[1] * py + mat16[2] * pz + mat16[9]) * sc;
                    sy = (mat16[3] * px + mat16[4] * py + mat16[5] * pz + mat16[10]) * sc;
                    return true;
                }
                return toSketchMetersCom(pMm, sx, sy);
            };

            int totalSegs = 0;
            for (const auto& rawLoop : spec.cutoutLoops3dMm) {
                std::vector<Vec3> loop = simplifyClosedLoop3d(rawLoop, 0.045);
                if (loop.size() < 3) continue;
                std::vector<std::pair<double, double>> skPts;
                skPts.reserve(loop.size());
                for (const auto& p : loop) {
                    double sx = 0.0, sy = 0.0;
                    if (toSketchMeters(p, sx, sy)) {
                        if (skPts.empty() || std::hypot(sx - skPts.back().first, sy - skPts.back().second) > 1e-6) {
                            skPts.emplace_back(sx, sy);
                        }
                    }
                }
                if (skPts.size() < 3) continue;
                if (std::hypot(skPts.front().first - skPts.back().first,
                               skPts.front().second - skPts.back().second) <= 1e-6) {
                    skPts.pop_back();
                }
                if (skPts.size() < 3) continue;

                for (size_t k = 0; k < skPts.size(); ++k) {
                    const auto& a = skPts[k];
                    const auto& b = skPts[(k + 1) % skPts.size()];
                    ComVariant x1 = ComVariant::fromDouble(a.first);
                    ComVariant y1 = ComVariant::fromDouble(a.second);
                    ComVariant z1 = ComVariant::fromDouble(0.0);
                    ComVariant x2 = ComVariant::fromDouble(b.first);
                    ComVariant y2 = ComVariant::fromDouble(b.second);
                    ComVariant z2 = ComVariant::fromDouble(0.0);
                    ComVariant segRes;
                    if (skMgr.invoke(L"CreateLine", {x1.raw(), y1.raw(), z1.raw(), x2.raw(), y2.raw(), z2.raw()}, segRes, ign)) {
                        totalSegs++;
                    }
                }
            }

            skMgr.setProperty(L"DisplayWhenAdded", vTrue.raw(), ign);
            skMgr.setProperty(L"AddToDB", vFalse.raw(), ign);
            skMgr.invoke(L"InsertSketch", {vTrue.raw()}, r, ign);
            if (totalSegs == 0) return;
            sketchesAdded++;

            ComVariant pos0 = ComVariant::fromInt(0);
            ComVariant lastFeatRes;
            if (modelDoc.invoke(L"FeatureByPositionReverse", {pos0.raw()}, lastFeatRes, ign) && lastFeatRes.isDispatch()) {
                ComObject skFeat(lastFeatRes.asDispatchAddRef(), false);
                modelDoc.invoke(L"ClearSelection2", {vTrue.raw()}, r, ign);

                ComVariant m0 = ComVariant::fromInt(0);
                skFeat.invoke(L"Select2", {vFalse.raw(), m0.raw()}, r, ign);

                ComVariant sdRes;
                if (selMgr.invoke(L"CreateSelectData", {}, sdRes, ign) && sdRes.isDispatch()) {
                    ComObject sdObj(sdRes.asDispatchAddRef(), false);
                    ComVariant m8 = ComVariant::fromInt(8);
                    sdObj.setProperty(L"Mark", m8.raw(), ign);
                    ComVariant sdArg = ComVariant::fromDispatch(sdObj.get());
                    targetBody.invoke(L"Select2", {vTrue.raw(), sdArg.raw()}, r, ign);
                }

                // FeatureCut3 (26 args):
                // - Blind (Sd=True, T1=0, D1=depthMm) for 2.5D pocket
                // - Through-All Both (Sd=False, T1=1, T2=1) for 2D cutout
                ComVariant vSd = ComVariant::fromBool(isBlind);
                ComVariant vT1 = ComVariant::fromInt(isBlind ? 0 : 1);
                ComVariant vT2 = ComVariant::fromInt(isBlind ? 0 : 1);
                ComVariant vD1 = ComVariant::fromDouble((isBlind ? depthMm : (spec.thicknessMm + 2.0)) * 0.001);
                ComVariant vD2 = ComVariant::fromDouble(isBlind ? 0.0 : ((spec.thicknessMm + 2.0) * 0.001));
                ComVariant vZ  = ComVariant::fromDouble(0.0);
                ComVariant vT0 = ComVariant::fromInt(0);
                ComVariant cutRes;
                if (featMgr.invoke(L"FeatureCut3",
                                   {vSd.raw(), vFalse.raw(), vFalse.raw(),
                                    vT1.raw(), vT2.raw(), vD1.raw(), vD2.raw(),
                                    vFalse.raw(), vFalse.raw(), vFalse.raw(), vFalse.raw(),
                                    vZ.raw(), vZ.raw(),
                                    vFalse.raw(), vFalse.raw(), vFalse.raw(), vFalse.raw(),
                                    vFalse.raw(),
                                    vTrue.raw(),
                                    vFalse.raw(),
                                    vFalse.raw(), vFalse.raw(), vFalse.raw(),
                                    vT0.raw(), vZ.raw(), vFalse.raw()},
                                   cutRes, ign) && cutRes.isDispatch()) {
                    boardsCutSuccess++;
                }
            }
        };

        if (spec.is25DPocket && spec.pocketDepthMm > 0.05) {
            sketchAndCutFace(posFace, true, spec.pocketDepthMm);
            if (spec.doubleSided && negFace.valid()) {
                sketchAndCutFace(negFace, true, spec.pocketDepthMm);
            }
        } else {
            sketchAndCutFace(posFace, false, spec.thicknessMm);
        }
    }

    // Restore SolidWorks UI updates, then Rebuild & Save copied .SLDPRT
    restoreSwUi();
    {
        ComVariant r;
        modelDoc.invoke(L"ForceRebuild3", {ComVariant::fromBool(false).raw()}, r, ign);
    }

    long saveErrs = 0, saveWarns = 0;
    ComVariant vOpt = ComVariant::fromInt(kSwSaveAsOptions_Silent);
    ComVariant vSE = ComVariant::fromByRefLong(&saveErrs);
    ComVariant vSW = ComVariant::fromByRefLong(&saveWarns);
    ComVariant saveRes;
    bool saved = modelDoc.invoke(L"Save3", {vOpt.raw(), vSE.raw(), vSW.raw()}, saveRes, errorOut) &&
                 (saveRes.asLong(0) != 0);

    std::string extraNote;
    if (saved && opts.versionMode != SwExportVersionMode::CurrentVersion && sketchesAdded > 0) {
        int delta = (opts.versionMode == SwExportVersionMode::Previous1Year) ? 1 : 2;
        if (swYear >= 2024) {
            int targetYear = swYear - delta;
            long versionCode = static_cast<long>((targetYear - 2007) * 1000);
            fs::path prevPath = outputSldprtPath.parent_path() /
                                (outputSldprtPath.stem().string() + "_SW" + std::to_string(targetYear) + ".SLDPRT");
            if (fs::exists(prevPath)) {
                std::error_code ec;
                fs::remove(prevPath, ec);
            }
            ComVariant extRes;
            if (modelDoc.getProperty(L"Extension", extRes, ign) && extRes.isDispatch()) {
                ComObject extObj(extRes.asDispatchAddRef(), false);
                auto trySavePrev = [&](long verArg) -> bool {
                    ComVariant advRes;
                    ComVariant vZero = ComVariant::fromInt(0);
                    if (!extObj.invoke(L"GetAdvancedSaveAsOptions", {vZero.raw()}, advRes, ign) || !advRes.isDispatch()) {
                        return false;
                    }
                    ComObject advObj(advRes.asDispatchAddRef(), false);
                    ComVariant vVer = ComVariant::fromInt(verArg);
                    ComVariant vCopy = ComVariant::fromBool(true);
                    advObj.setProperty(L"SaveAsPreviousVersion", vVer.raw(), ign);
                    advObj.setProperty(L"SaveAllAsCopy", vCopy.raw(), ign);

                    long pErrs = 0, pWarns = 0;
                    ComVariant vOutP = ComVariant::fromUtf8(fs::absolute(prevPath).string());
                    ComVariant vCur = ComVariant::fromInt(kSwSaveAsCurrentVersion);
                    ComVariant vOpts = ComVariant::fromInt(kSwSaveAsOptions_Silent | kSwSaveAsOptions_Copy);
                    ComVariant vNull = ComVariant::fromDispatch(nullptr);
                    ComVariant vAdv = ComVariant::fromDispatch(advObj.get());
                    ComVariant vPE = ComVariant::fromByRefLong(&pErrs);
                    ComVariant vPW = ComVariant::fromByRefLong(&pWarns);
                    ComVariant sr;
                    if (extObj.invoke(L"SaveAs3",
                                      {vOutP.raw(), vCur.raw(), vOpts.raw(), vNull.raw(), vAdv.raw(), vPE.raw(), vPW.raw()},
                                      sr, ign)) {
                        return (sr.asLong(0) != 0) && fs::exists(prevPath);
                    }
                    return false;
                };

                if (trySavePrev(versionCode) || trySavePrev(static_cast<long>(delta))) {
                    if (outPrevVersionPath) *outPrevVersionPath = prevPath;
                    extraNote = "Also saved SW " + std::to_string(targetYear) + " copy.";
                } else {
                    extraNote = "Previous-version save requires active SW subscription (use universal .x_t).";
                }
            }
        } else if (swYear > 2000) {
            extraNote = "Installed SW " + std::to_string(swYear) + " cannot downgrade natively (needs SW 2024+); use universal .x_t.";
        }
    }

    if (saved && opts.alsoExportParasolidXt && sketchesAdded > 0) {
        fs::path xtPath = outputSldprtPath.parent_path() / (outputSldprtPath.stem().string() + "_universal.x_t");
        if (fs::exists(xtPath)) {
            std::error_code ec;
            fs::remove(xtPath, ec);
        }
        ComVariant vXtOut = ComVariant::fromUtf8(fs::absolute(xtPath).string());
        ComVariant vCur = ComVariant::fromInt(kSwSaveAsCurrentVersion);
        ComVariant vOpts = ComVariant::fromInt(kSwSaveAsOptions_Silent | kSwSaveAsOptions_Copy);
        ComVariant xtRes;
        std::string xtErr;
        if (modelDoc.invoke(L"SaveAs3", {vXtOut.raw(), vCur.raw(), vOpts.raw()}, xtRes, xtErr) &&
            xtRes.asLong(-1) == 0 && fs::exists(xtPath)) {
            if (outParasolidPath) *outParasolidPath = xtPath;
        }
    }

    closeCopiedDoc();

    if (!saved) {
        if (errorOut.empty()) errorOut = "SolidWorks Save3 failed (err=" + std::to_string(saveErrs) + ").";
        return false;
    }
    if (sketchesAdded == 0) {
        errorOut = "Could not locate matching board planar face in .SLDPRT.";
        return false;
    }
    if (boardsCutSuccess < sketchesAdded) {
        errorOut = "Saved copied .SLDPRT with " + std::to_string(sketchesAdded) +
                   " sketch(es), " + std::to_string(boardsCutSuccess) + " Cut-Extrude(s) succeeded.";
    } else if (!extraNote.empty()) {
        errorOut = extraNote;
    }
    return true;
}

} // namespace bto
#else
namespace bto {
bool SolidWorksBridge::isSolidWorksAvailable() { return false; }
int SolidWorksBridge::detectInstalledSolidWorksYear() { return 0; }
void SolidWorksBridge::shutdownBackgroundInstance() {}
bool SolidWorksBridge::exportPartToStep(const std::filesystem::path&,
                                        const std::filesystem::path&,
                                        SwExportResult&,
                                        std::string& errorOut) {
    errorOut = "SolidWorks COM bridge is only supported on Windows.";
    return false;
}
bool SolidWorksBridge::exportOptimizedSldprt(const std::filesystem::path&,
                                             const std::filesystem::path&,
                                             const std::vector<SwBoardCutSpec>&,
                                             std::string& errorOut,
                                             const SwExportOptions&,
                                             std::filesystem::path*,
                                             std::filesystem::path*) {
    errorOut = "SolidWorks COM bridge is only supported on Windows.";
    return false;
}
} // namespace bto
#endif
