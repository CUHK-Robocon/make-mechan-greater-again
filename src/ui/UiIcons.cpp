#include "ui/UiIcons.hpp"
#include "core/I18n.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace bto::ui {

namespace {

inline ImU32 rgba(int r, int g, int b, int a, bool disabled) {
    int finalA = disabled ? std::max(55, (a * 95) / 255) : a;
    return IM_COL32(r, g, b, finalA);
}

void drawIsometricBox(ImDrawList* dl,
                      ImVec2 c,
                      float r,
                      float t,
                      ImU32 stroke,
                      ImU32 topFill,
                      ImU32 leftFill,
                      ImU32 rightFill) {
    const float dx = r * 0.86f;
    const float dy = r * 0.46f;
    ImVec2 pTop(c.x, c.y - r * 0.92f);
    ImVec2 pLeftTop(c.x - dx, c.y - dy);
    ImVec2 pRightTop(c.x + dx, c.y - dy);
    ImVec2 pMid(c.x, c.y);
    ImVec2 pLeftBot(c.x - dx, c.y + dy);
    ImVec2 pRightBot(c.x + dx, c.y + dy);
    ImVec2 pBot(c.x, c.y + r * 0.92f);

    if ((topFill >> 24) > 0) {
        ImVec2 topPoly[4] = {pTop, pRightTop, pMid, pLeftTop};
        dl->AddConvexPolyFilled(topPoly, 4, topFill);
    }
    if ((leftFill >> 24) > 0) {
        ImVec2 leftPoly[4] = {pLeftTop, pMid, pBot, pLeftBot};
        dl->AddConvexPolyFilled(leftPoly, 4, leftFill);
    }
    if ((rightFill >> 24) > 0) {
        ImVec2 rightPoly[4] = {pMid, pRightTop, pRightBot, pBot};
        dl->AddConvexPolyFilled(rightPoly, 4, rightFill);
    }

    ImVec2 outline[6] = {pTop, pRightTop, pRightBot, pBot, pLeftBot, pLeftTop};
    dl->AddPolyline(outline, 6, stroke, ImDrawFlags_Closed, t);
    dl->AddLine(pLeftTop, pMid, stroke, t);
    dl->AddLine(pRightTop, pMid, stroke, t);
    dl->AddLine(pMid, pBot, stroke, t);
}

void drawArrowHead(ImDrawList* dl, ImVec2 tip, ImVec2 dirUnit, float headLen, float headHalfW, ImU32 col) {
    ImVec2 perp(-dirUnit.y, dirUnit.x);
    ImVec2 base(tip.x - dirUnit.x * headLen, tip.y - dirUnit.y * headLen);
    ImVec2 p1(base.x + perp.x * headHalfW, base.y + perp.y * headHalfW);
    ImVec2 p2(base.x - perp.x * headHalfW, base.y - perp.y * headHalfW);
    dl->AddTriangleFilled(tip, p1, p2, col);
}

} // namespace

void drawVectorIcon(ImDrawList* dl, IconId id, ImVec2 c, float sizePx, bool disabled) {
    if (!dl || sizePx <= 2.0f) return;

    const float r = sizePx * 0.42f;
    const float t = std::max(1.25f, sizePx * 0.082f);
    const float tThin = std::max(1.0f, sizePx * 0.058f);

    const ImU32 white  = rgba(235, 240, 248, 255, disabled);
    const ImU32 muted  = rgba(155, 170, 190, 235, disabled);
    const ImU32 blue   = rgba(78, 172, 255, 255, disabled);
    const ImU32 blueF  = rgba(52, 125, 210, 155, disabled);
    const ImU32 cyan   = rgba(84, 224, 236, 255, disabled);
    const ImU32 green  = rgba(76, 216, 134, 255, disabled);
    const ImU32 greenF = rgba(52, 165, 98, 160, disabled);
    const ImU32 amber  = rgba(245, 198, 72, 255, disabled);
    const ImU32 amberF = rgba(212, 155, 42, 175, disabled);
    const ImU32 orange = rgba(246, 142, 58, 255, disabled);
    const ImU32 red    = rgba(238, 88, 92, 255, disabled);
    const ImU32 redF   = rgba(190, 56, 62, 155, disabled);

    switch (id) {
        case IconId::Home: {
            ImVec2 roof[3] = {
                ImVec2(c.x, c.y - r * 0.92f),
                ImVec2(c.x + r * 0.95f, c.y - r * 0.02f),
                ImVec2(c.x - r * 0.95f, c.y - r * 0.02f)
            };
            dl->AddTriangleFilled(roof[0], roof[1], roof[2], blueF);
            dl->AddPolyline(roof, 3, blue, ImDrawFlags_Closed, t);
            dl->AddRectFilled(ImVec2(c.x - r * 0.62f, c.y),
                              ImVec2(c.x + r * 0.62f, c.y + r * 0.85f),
                              rgba(215, 225, 240, 70, disabled), 1.5f);
            dl->AddRect(ImVec2(c.x - r * 0.62f, c.y),
                        ImVec2(c.x + r * 0.62f, c.y + r * 0.85f),
                        white, 1.5f, 0, t);
            dl->AddRectFilled(ImVec2(c.x - r * 0.18f, c.y + r * 0.30f),
                              ImVec2(c.x + r * 0.18f, c.y + r * 0.85f),
                              amber, 1.0f);
            break;
        }
        case IconId::OpenFile: {
            // Amber folder body + open cyan/blue file sheet peeking up
            ImVec2 sheetMin(c.x - r * 0.48f, c.y - r * 0.88f);
            ImVec2 sheetMax(c.x + r * 0.48f, c.y + r * 0.15f);
            dl->AddRectFilled(sheetMin, sheetMax, blueF, 1.5f);
            dl->AddRect(sheetMin, sheetMax, blue, 1.5f, 0, tThin);

            ImVec2 back[4] = {
                ImVec2(c.x - r * 0.92f, c.y - r * 0.38f),
                ImVec2(c.x - r * 0.25f, c.y - r * 0.38f),
                ImVec2(c.x - r * 0.08f, c.y - r * 0.18f),
                ImVec2(c.x + r * 0.82f, c.y - r * 0.18f)
            };
            dl->AddPolyline(back, 4, amber, ImDrawFlags_None, t);
            ImVec2 front[4] = {
                ImVec2(c.x - r * 0.92f, c.y - r * 0.18f),
                ImVec2(c.x + r * 0.82f, c.y - r * 0.18f),
                ImVec2(c.x + r * 0.94f, c.y + r * 0.80f),
                ImVec2(c.x - r * 0.80f, c.y + r * 0.80f)
            };
            dl->AddConvexPolyFilled(front, 4, amberF);
            dl->AddPolyline(front, 4, amber, ImDrawFlags_Closed, t);
            break;
        }
        case IconId::LoadSession: {
            // Document + circular resume arrow
            dl->AddRect(ImVec2(c.x - r * 0.62f, c.y - r * 0.84f),
                        ImVec2(c.x + r * 0.46f, c.y + r * 0.78f),
                        white, 2.0f, 0, tThin);
            dl->AddLine(ImVec2(c.x - r * 0.36f, c.y - r * 0.42f),
                        ImVec2(c.x + r * 0.20f, c.y - r * 0.42f), muted, tThin);
            dl->AddLine(ImVec2(c.x - r * 0.36f, c.y - r * 0.08f),
                        ImVec2(c.x + r * 0.15f, c.y - r * 0.08f), muted, tThin);
            // Green circular reload arc + arrowhead at bottom-right
            ImVec2 ac(c.x + r * 0.42f, c.y + r * 0.42f);
            float ar = r * 0.44f;
            dl->AddCircleFilled(ac, ar, rgba(22, 32, 46, 220, disabled), 16);
            dl->AddCircle(ac, ar, green, 16, t);
            drawArrowHead(dl, ImVec2(ac.x + ar * 0.85f, ac.y + ar * 0.15f), ImVec2(0.0f, 1.0f), r * 0.34f, r * 0.22f, green);
            break;
        }
        case IconId::TempFolder: {
            ImVec2 tab[6] = {
                ImVec2(c.x - r * 0.90f, c.y - r * 0.64f),
                ImVec2(c.x - r * 0.18f, c.y - r * 0.64f),
                ImVec2(c.x + r * 0.04f, c.y - r * 0.38f),
                ImVec2(c.x + r * 0.90f, c.y - r * 0.38f),
                ImVec2(c.x + r * 0.90f, c.y + r * 0.76f),
                ImVec2(c.x - r * 0.90f, c.y + r * 0.76f)
            };
            dl->AddConvexPolyFilled(tab, 6, amberF);
            dl->AddPolyline(tab, 6, amber, ImDrawFlags_Closed, t);
            dl->AddLine(ImVec2(c.x - r * 0.40f, c.y + r * 0.18f),
                        ImVec2(c.x + r * 0.40f, c.y + r * 0.18f), white, tThin);
            break;
        }
        case IconId::Save: {
            // SolidWorks-style classic floppy save icon (blue casing + white label + silver shutter)
            ImVec2 fMin(c.x - r * 0.82f, c.y - r * 0.82f);
            ImVec2 fMax(c.x + r * 0.82f, c.y + r * 0.82f);
            dl->AddRectFilled(fMin, fMax, blueF, 2.0f);
            dl->AddRect(fMin, fMax, blue, 2.0f, 0, t);
            // Top silver shutter
            dl->AddRectFilled(ImVec2(c.x - r * 0.44f, fMin.y + tThin),
                              ImVec2(c.x + r * 0.36f, c.y - r * 0.18f),
                              white, 1.0f);
            // Bottom label area
            dl->AddRectFilled(ImVec2(c.x - r * 0.56f, c.y + r * 0.12f),
                              ImVec2(c.x + r * 0.56f, fMax.y - tThin),
                              rgba(235, 240, 248, 220, disabled), 1.0f);
            break;
        }
        case IconId::Export:
        case IconId::StepExport: {
            // 3D Part box with strong green outward arrow
            drawIsometricBox(dl, ImVec2(c.x - r * 0.18f, c.y + r * 0.10f), r * 0.62f, tThin,
                             white, blueF, rgba(45, 95, 160, 140, disabled), rgba(35, 75, 130, 140, disabled));
            ImVec2 aStart(c.x + r * 0.15f, c.y - r * 0.10f);
            ImVec2 aEnd(c.x + r * 0.92f, c.y - r * 0.82f);
            dl->AddLine(aStart, aEnd, green, t * 1.15f);
            ImVec2 dir(aEnd.x - aStart.x, aEnd.y - aStart.y);
            float len = std::max(1e-4f, std::sqrt(dir.x * dir.x + dir.y * dir.y));
            dir.x /= len;
            dir.y /= len;
            drawArrowHead(dl, aEnd, dir, r * 0.52f, r * 0.32f, green);
            break;
        }
        case IconId::UiScale: {
            // Two overlapping 'A' / resize corner arrows
            dl->AddRect(ImVec2(c.x - r * 0.80f, c.y - r * 0.68f),
                        ImVec2(c.x + r * 0.80f, c.y + r * 0.68f),
                        muted, 2.0f, 0, tThin);
            // Magnify + diagonal zoom arrow
            dl->AddLine(ImVec2(c.x - r * 0.45f, c.y + r * 0.38f),
                        ImVec2(c.x + r * 0.45f, c.y - r * 0.38f), cyan, t);
            drawArrowHead(dl, ImVec2(c.x + r * 0.52f, c.y - r * 0.44f), ImVec2(0.76f, -0.65f), r * 0.36f, r * 0.22f, cyan);
            drawArrowHead(dl, ImVec2(c.x - r * 0.52f, c.y + r * 0.44f), ImVec2(-0.76f, 0.65f), r * 0.36f, r * 0.22f, cyan);
            break;
        }
        case IconId::DemoPlay: {
            dl->AddCircleFilled(c, r * 0.86f, greenF, 24);
            dl->AddCircle(c, r * 0.86f, green, 24, t);
            ImVec2 tri[3] = {
                ImVec2(c.x - r * 0.26f, c.y - r * 0.44f),
                ImVec2(c.x + r * 0.48f, c.y),
                ImVec2(c.x - r * 0.26f, c.y + r * 0.44f)
            };
            dl->AddTriangleFilled(tri[0], tri[1], tri[2], white);
            break;
        }
        case IconId::VersionInfo: {
            dl->AddCircleFilled(c, r * 0.84f, blueF, 24);
            dl->AddCircle(c, r * 0.84f, blue, 24, t);
            dl->AddCircleFilled(ImVec2(c.x, c.y - r * 0.38f), std::max(1.4f, r * 0.14f), white, 12);
            dl->AddLine(ImVec2(c.x, c.y - r * 0.12f), ImVec2(c.x, c.y + r * 0.46f), white, t * 1.1f);
            break;
        }
        case IconId::FuncBoardTopOpt: {
            // Lightened mounting plate with triangular cutout pockets + bolt holes
            ImVec2 plate[5] = {
                ImVec2(c.x - r * 0.84f, c.y - r * 0.72f),
                ImVec2(c.x + r * 0.84f, c.y - r * 0.72f),
                ImVec2(c.x + r * 0.84f, c.y + r * 0.34f),
                ImVec2(c.x + r * 0.28f, c.y + r * 0.78f),
                ImVec2(c.x - r * 0.84f, c.y + r * 0.78f)
            };
            dl->AddConvexPolyFilled(plate, 5, blueF);
            dl->AddPolyline(plate, 5, blue, ImDrawFlags_Closed, t);
            // Cutout pocket triangle inside board
            ImVec2 cut[3] = {
                ImVec2(c.x - r * 0.42f, c.y - r * 0.32f),
                ImVec2(c.x + r * 0.34f, c.y - r * 0.32f),
                ImVec2(c.x - r * 0.42f, c.y + r * 0.36f)
            };
            dl->AddTriangleFilled(cut[0], cut[1], cut[2], rgba(22, 28, 38, 225, disabled));
            dl->AddTriangle(cut[0], cut[1], cut[2], cyan, tThin);
            // Corner bolt holes
            float hr = std::max(1.5f, r * 0.14f);
            dl->AddCircleFilled(ImVec2(c.x - r * 0.56f, c.y - r * 0.48f), hr, amber, 12);
            dl->AddCircleFilled(ImVec2(c.x + r * 0.54f, c.y - r * 0.48f), hr, amber, 12);
            dl->AddCircleFilled(ImVec2(c.x - r * 0.56f, c.y + r * 0.54f), hr, amber, 12);
            break;
        }
        case IconId::FuncFabricate: {
            // Fabrication output: flat cyan 2D sheet + isometric 3D solid + green export arrow
            ImVec2 sh[4] = {
                ImVec2(c.x - r * 0.88f, c.y - r * 0.62f),
                ImVec2(c.x - r * 0.02f, c.y - r * 0.62f),
                ImVec2(c.x - r * 0.02f, c.y + r * 0.56f),
                ImVec2(c.x - r * 0.88f, c.y + r * 0.56f)
            };
            dl->AddRectFilled(sh[0], sh[2], blueF, 1.5f);
            dl->AddRect(sh[0], sh[2], cyan, 1.5f, 0, tThin);
            dl->AddCircle(ImVec2(c.x - r * 0.45f, c.y - r * 0.03f), std::max(1.8f, r * 0.18f), cyan, 12, tThin);
            drawIsometricBox(dl, ImVec2(c.x + r * 0.36f, c.y + r * 0.22f), r * 0.46f, tThin,
                             white, amberF, rgba(190, 125, 32, 150, disabled), rgba(150, 90, 22, 150, disabled));
            ImVec2 aStart(c.x + r * 0.08f, c.y - r * 0.22f);
            ImVec2 aEnd(c.x + r * 0.88f, c.y - r * 0.82f);
            dl->AddLine(aStart, aEnd, green, t * 1.15f);
            ImVec2 dVec(aEnd.x - aStart.x, aEnd.y - aStart.y);
            float dLen = std::max(1e-4f, std::sqrt(dVec.x * dVec.x + dVec.y * dVec.y));
            drawArrowHead(dl, aEnd, ImVec2(dVec.x / dLen, dVec.y / dLen), r * 0.44f, r * 0.28f, green);
            break;
        }
        case IconId::FuncSlotFuture: {
            // Dashed / slotted grid + plus sign representing future f2/f3/f4 module hub
            ImVec2 pMin(c.x - r * 0.78f, c.y - r * 0.78f);
            ImVec2 pMax(c.x + r * 0.78f, c.y + r * 0.78f);
            dl->AddRect(pMin, pMax, muted, 3.0f, 0, tThin);
            dl->AddLine(ImVec2(c.x - r * 0.38f, c.y), ImVec2(c.x + r * 0.38f, c.y), cyan, t);
            dl->AddLine(ImVec2(c.x, c.y - r * 0.38f), ImVec2(c.x, c.y + r * 0.38f), cyan, t);
            break;
        }
        case IconId::StepVerify: {
            // Stacked colored layers (Board / Tube / Shaft) + checkmark
            dl->AddRectFilled(ImVec2(c.x - r * 0.80f, c.y - r * 0.68f),
                              ImVec2(c.x + r * 0.25f, c.y - r * 0.24f), greenF, 1.5f);
            dl->AddRect(ImVec2(c.x - r * 0.80f, c.y - r * 0.68f),
                        ImVec2(c.x + r * 0.25f, c.y - r * 0.24f), green, 1.5f, 0, tThin);

            dl->AddRectFilled(ImVec2(c.x - r * 0.55f, c.y - r * 0.10f),
                              ImVec2(c.x + r * 0.50f, c.y + r * 0.34f), blueF, 1.5f);
            dl->AddRect(ImVec2(c.x - r * 0.55f, c.y - r * 0.10f),
                        ImVec2(c.x + r * 0.50f, c.y + r * 0.34f), blue, 1.5f, 0, tThin);

            dl->AddRectFilled(ImVec2(c.x - r * 0.30f, c.y + r * 0.44f),
                              ImVec2(c.x + r * 0.75f, c.y + r * 0.82f), amberF, 1.5f);
            dl->AddRect(ImVec2(c.x - r * 0.30f, c.y + r * 0.44f),
                        ImVec2(c.x + r * 0.75f, c.y + r * 0.82f), amber, 1.5f, 0, tThin);
            break;
        }
        case IconId::StepConfirm: {
            // Green shield/badge checkmark -> Step 3
            dl->AddCircleFilled(c, r * 0.82f, greenF, 24);
            dl->AddCircle(c, r * 0.82f, green, 24, t);
            ImVec2 chk[3] = {
                ImVec2(c.x - r * 0.42f, c.y + r * 0.02f),
                ImVec2(c.x - r * 0.10f, c.y + r * 0.34f),
                ImVec2(c.x + r * 0.48f, c.y - r * 0.32f)
            };
            dl->AddPolyline(chk, 3, white, ImDrawFlags_None, t * 1.25f);
            break;
        }
        case IconId::StepOptimize: {
            // Truss diamond lattice + cyan cutouts
            ImVec2 outer[4] = {
                ImVec2(c.x - r * 0.84f, c.y - r * 0.72f),
                ImVec2(c.x + r * 0.84f, c.y - r * 0.72f),
                ImVec2(c.x + r * 0.84f, c.y + r * 0.72f),
                ImVec2(c.x - r * 0.84f, c.y + r * 0.72f)
            };
            dl->AddRectFilled(outer[0], outer[2], greenF, 2.0f);
            dl->AddRect(outer[0], outer[2], green, 2.0f, 0, t);
            dl->AddLine(outer[0], outer[2], amber, tThin);
            dl->AddLine(outer[1], outer[3], amber, tThin);
            dl->AddCircleFilled(c, r * 0.22f, rgba(22, 30, 42, 240, disabled), 16);
            dl->AddCircle(c, r * 0.22f, cyan, 16, tThin);
            break;
        }
        case IconId::FitView: {
            // Magnifying glass + expand corner brackets
            float corner = r * 0.32f;
            float b = r * 0.82f;
            // TL
            dl->AddLine(ImVec2(c.x - b, c.y - b), ImVec2(c.x - b + corner, c.y - b), blue, t);
            dl->AddLine(ImVec2(c.x - b, c.y - b), ImVec2(c.x - b, c.y - b + corner), blue, t);
            // TR
            dl->AddLine(ImVec2(c.x + b, c.y - b), ImVec2(c.x + b - corner, c.y - b), blue, t);
            dl->AddLine(ImVec2(c.x + b, c.y - b), ImVec2(c.x + b, c.y - b + corner), blue, t);
            // BL
            dl->AddLine(ImVec2(c.x - b, c.y + b), ImVec2(c.x - b + corner, c.y + b), blue, t);
            dl->AddLine(ImVec2(c.x - b, c.y + b), ImVec2(c.x - b, c.y + b - corner), blue, t);
            // BR
            dl->AddLine(ImVec2(c.x + b, c.y + b), ImVec2(c.x + b - corner, c.y + b), blue, t);
            dl->AddLine(ImVec2(c.x + b, c.y + b), ImVec2(c.x + b, c.y + b - corner), blue, t);
            // Center box
            dl->AddRectFilled(ImVec2(c.x - r * 0.32f, c.y - r * 0.32f),
                              ImVec2(c.x + r * 0.32f, c.y + r * 0.32f),
                              white, 1.0f);
            break;
        }
        case IconId::ViewIso: {
            drawIsometricBox(dl, c, r * 0.88f, t, white, blueF,
                             rgba(62, 118, 185, 130, disabled),
                             rgba(42, 84, 145, 130, disabled));
            break;
        }
        case IconId::ViewFront: {
            drawIsometricBox(dl, c, r * 0.86f, tThin, muted, 0, blueF, 0);
            break;
        }
        case IconId::ViewTop: {
            drawIsometricBox(dl, c, r * 0.86f, tThin, muted, cyan, 0, 0);
            break;
        }
        case IconId::ViewRight: {
            drawIsometricBox(dl, c, r * 0.86f, tThin, muted, 0, 0, amberF);
            break;
        }
        case IconId::ToolInspect: {
            // Precision pointer cursor arrow
            ImVec2 cursor[6] = {
                ImVec2(c.x - r * 0.45f, c.y - r * 0.80f),
                ImVec2(c.x + r * 0.62f, c.y + r * 0.18f),
                ImVec2(c.x + r * 0.08f, c.y + r * 0.22f),
                ImVec2(c.x + r * 0.32f, c.y + r * 0.78f),
                ImVec2(c.x + r * 0.06f, c.y + r * 0.86f),
                ImVec2(c.x - r * 0.18f, c.y + r * 0.28f)
            };
            dl->AddConvexPolyFilled(cursor, 6, white);
            dl->AddPolyline(cursor, 6, blue, ImDrawFlags_Closed, tThin);
            break;
        }
        case IconId::ToolConnectHoles: {
            // Two holes connected by glowing amber truss struts
            ImVec2 h1(c.x - r * 0.56f, c.y + r * 0.45f);
            ImVec2 h2(c.x + r * 0.56f, c.y - r * 0.45f);
            ImVec2 h3(c.x + r * 0.52f, c.y + r * 0.52f);
            dl->AddLine(h1, h2, amber, t);
            dl->AddLine(h2, h3, amber, tThin);
            dl->AddLine(h1, h3, amber, tThin);
            float hr = std::max(2.0f, r * 0.24f);
            dl->AddCircleFilled(h1, hr, rgba(20, 26, 36, 255, disabled), 14);
            dl->AddCircle(h1, hr, cyan, 14, t);
            dl->AddCircleFilled(h2, hr, rgba(20, 26, 36, 255, disabled), 14);
            dl->AddCircle(h2, hr, cyan, 14, t);
            dl->AddCircleFilled(h3, hr * 0.8f, rgba(20, 26, 36, 255, disabled), 14);
            dl->AddCircle(h3, hr * 0.8f, white, 14, tThin);
            break;
        }
        case IconId::ToolCombinePockets: {
            // Two pocket polygons with merge bridge arrows
            dl->AddRectFilled(ImVec2(c.x - r * 0.84f, c.y - r * 0.52f),
                              ImVec2(c.x - r * 0.14f, c.y + r * 0.52f), cyan, 1.5f);
            dl->AddRectFilled(ImVec2(c.x + r * 0.14f, c.y - r * 0.52f),
                              ImVec2(c.x + r * 0.84f, c.y + r * 0.52f), cyan, 1.5f);
            dl->AddLine(ImVec2(c.x - r * 0.22f, c.y), ImVec2(c.x + r * 0.22f, c.y), amber, t * 1.3f);
            break;
        }
        case IconId::ToolSymmetry: {
            // Vertical mirror line + symmetric left/right halves
            for (float y = -0.82f; y <= 0.72f; y += 0.36f) {
                dl->AddLine(ImVec2(c.x, c.y + r * y), ImVec2(c.x, c.y + r * (y + 0.18f)), red, t);
            }
            ImVec2 leftTri[3] = {
                ImVec2(c.x - r * 0.22f, c.y - r * 0.55f),
                ImVec2(c.x - r * 0.82f, c.y + r * 0.48f),
                ImVec2(c.x - r * 0.22f, c.y + r * 0.48f)
            };
            ImVec2 rightTri[3] = {
                ImVec2(c.x + r * 0.22f, c.y - r * 0.55f),
                ImVec2(c.x + r * 0.82f, c.y + r * 0.48f),
                ImVec2(c.x + r * 0.22f, c.y + r * 0.48f)
            };
            dl->AddTriangleFilled(leftTri[0], leftTri[1], leftTri[2], blueF);
            dl->AddTriangle(leftTri[0], leftTri[1], leftTri[2], blue, tThin);
            dl->AddTriangle(rightTri[0], rightTri[1], rightTri[2], cyan, tThin);
            break;
        }
        case IconId::ToolTagRole: {
            // Mounting hole ring + directional orange/green role tag
            dl->AddCircle(ImVec2(c.x - r * 0.16f, c.y), r * 0.54f, white, 18, t);
            dl->AddCircleFilled(ImVec2(c.x - r * 0.16f, c.y), r * 0.20f, amber, 12);
            ImVec2 tag[4] = {
                ImVec2(c.x + r * 0.25f, c.y - r * 0.52f),
                ImVec2(c.x + r * 0.86f, c.y - r * 0.52f),
                ImVec2(c.x + r * 0.86f, c.y + r * 0.12f),
                ImVec2(c.x + r * 0.25f, c.y + r * 0.12f)
            };
            dl->AddConvexPolyFilled(tag, 4, orange);
            break;
        }
        case IconId::ToolToggleCutout: {
            // Rounded triangular pocket + toggle slash
            ImVec2 pkt[3] = {
                ImVec2(c.x, c.y - r * 0.72f),
                ImVec2(c.x + r * 0.74f, c.y + r * 0.62f),
                ImVec2(c.x - r * 0.74f, c.y + r * 0.62f)
            };
            dl->AddTriangleFilled(pkt[0], pkt[1], pkt[2], rgba(42, 145, 165, 110, disabled));
            dl->AddTriangle(pkt[0], pkt[1], pkt[2], cyan, t);
            dl->AddLine(ImVec2(c.x - r * 0.35f, c.y + r * 0.12f),
                        ImVec2(c.x + r * 0.35f, c.y + r * 0.12f), amber, t);
            break;
        }
        case IconId::ToolKeepIn: {
            // Solid green protected square block
            ImVec2 kMin(c.x - r * 0.72f, c.y - r * 0.72f);
            ImVec2 kMax(c.x + r * 0.72f, c.y + r * 0.72f);
            dl->AddRectFilled(kMin, kMax, greenF, 2.0f);
            dl->AddRect(kMin, kMax, green, 2.0f, 0, t);
            dl->AddLine(ImVec2(c.x - r * 0.36f, c.y), ImVec2(c.x + r * 0.36f, c.y), white, tThin);
            dl->AddLine(ImVec2(c.x, c.y - r * 0.36f), ImVec2(c.x, c.y + r * 0.36f), white, tThin);
            break;
        }
        case IconId::ToolVoid: {
            // Red void cutout X box
            ImVec2 vMin(c.x - r * 0.72f, c.y - r * 0.72f);
            ImVec2 vMax(c.x + r * 0.72f, c.y + r * 0.72f);
            dl->AddRectFilled(vMin, vMax, redF, 2.0f);
            dl->AddRect(vMin, vMax, red, 2.0f, 0, t);
            dl->AddLine(vMin, vMax, red, tThin);
            dl->AddLine(ImVec2(vMax.x, vMin.y), ImVec2(vMin.x, vMax.y), red, tThin);
            break;
        }
        case IconId::ToolEraser: {
            // Angled pink/white eraser block + sweep line
            ImVec2 tip(c.x - r * 0.56f, c.y + r * 0.16f);
            ImVec2 bot(c.x - r * 0.10f, c.y + r * 0.62f);
            ImVec2 rMid(c.x + r * 0.70f, c.y - r * 0.18f);
            ImVec2 top(c.x + r * 0.24f, c.y - r * 0.64f);
            ImVec2 body[4] = {top, rMid, bot, tip};
            dl->AddConvexPolyFilled(body, 4, redF);
            dl->AddPolyline(body, 4, white, ImDrawFlags_Closed, tThin);
            dl->AddLine(ImVec2(c.x - r * 0.16f, c.y - r * 0.24f),
                        ImVec2(c.x + r * 0.30f, c.y + r * 0.22f), white, tThin);
            dl->AddLine(ImVec2(c.x - r * 0.80f, c.y + r * 0.68f),
                        ImVec2(c.x + r * 0.62f, c.y + r * 0.68f), amber, tThin);
            break;
        }
        case IconId::Undo: {
            // Counter-clockwise curved undo arrow
            ImVec2 pts[6] = {
                ImVec2(c.x + r * 0.26f, c.y + r * 0.62f),
                ImVec2(c.x + r * 0.68f, c.y + r * 0.34f),
                ImVec2(c.x + r * 0.68f, c.y - r * 0.16f),
                ImVec2(c.x + r * 0.20f, c.y - r * 0.48f),
                ImVec2(c.x - r * 0.36f, c.y - r * 0.44f),
                ImVec2(c.x - r * 0.68f, c.y - r * 0.14f)
            };
            dl->AddPolyline(pts, 6, blue, ImDrawFlags_None, t * 1.15f);
            drawArrowHead(dl, pts[5], ImVec2(-0.76f, 0.65f), r * 0.48f, r * 0.34f, white);
            break;
        }
        case IconId::ClearEdits: {
            // Trash bin with amber/red lid & vertical ribs
            dl->AddLine(ImVec2(c.x - r * 0.72f, c.y - r * 0.46f),
                        ImVec2(c.x + r * 0.72f, c.y - r * 0.46f), red, t);
            dl->AddRect(ImVec2(c.x - r * 0.24f, c.y - r * 0.74f),
                        ImVec2(c.x + r * 0.24f, c.y - r * 0.46f), red, 1.0f, 0, tThin);
            ImVec2 can[4] = {
                ImVec2(c.x - r * 0.56f, c.y - r * 0.38f),
                ImVec2(c.x + r * 0.56f, c.y - r * 0.38f),
                ImVec2(c.x + r * 0.42f, c.y + r * 0.76f),
                ImVec2(c.x - r * 0.42f, c.y + r * 0.76f)
            };
            dl->AddConvexPolyFilled(can, 4, redF);
            dl->AddPolyline(can, 4, white, ImDrawFlags_Closed, tThin);
            dl->AddLine(ImVec2(c.x - r * 0.16f, c.y - r * 0.12f),
                        ImVec2(c.x - r * 0.12f, c.y + r * 0.50f), amber, tThin);
            dl->AddLine(ImVec2(c.x + r * 0.16f, c.y - r * 0.12f),
                        ImVec2(c.x + r * 0.12f, c.y + r * 0.50f), amber, tThin);
            break;
        }
        case IconId::ToolSupport: {
            // Engineering fixed triangle clamp + ground hatch
            ImVec2 tri[3] = {
                ImVec2(c.x, c.y - r * 0.68f),
                ImVec2(c.x + r * 0.72f, c.y + r * 0.42f),
                ImVec2(c.x - r * 0.72f, c.y + r * 0.42f)
            };
            dl->AddTriangleFilled(tri[0], tri[1], tri[2], greenF);
            dl->AddTriangle(tri[0], tri[1], tri[2], green, t);
            dl->AddLine(ImVec2(c.x - r * 0.85f, c.y + r * 0.46f),
                        ImVec2(c.x + r * 0.85f, c.y + r * 0.46f), white, t);
            for (float hx = -0.60f; hx <= 0.60f; hx += 0.40f) {
                dl->AddLine(ImVec2(c.x + r * hx, c.y + r * 0.48f),
                            ImVec2(c.x + r * (hx - 0.22f), c.y + r * 0.80f), muted, tThin);
            }
            break;
        }
        case IconId::ToolLoad: {
            // Bold red force arrow pointing down onto surface bar
            ImVec2 start(c.x, c.y - r * 0.84f);
            ImVec2 tip(c.x, c.y + r * 0.42f);
            dl->AddLine(start, tip, red, t * 1.4f);
            drawArrowHead(dl, tip, ImVec2(0.0f, 1.0f), r * 0.56f, r * 0.42f, red);
            dl->AddLine(ImVec2(c.x - r * 0.75f, c.y + r * 0.72f),
                        ImVec2(c.x + r * 0.75f, c.y + r * 0.72f), amber, t);
            break;
        }
        case IconId::Mode2D: {
            // Flat perforated sheet with through-cutout rectangles
            ImVec2 sMin(c.x - r * 0.82f, c.y - r * 0.62f);
            ImVec2 sMax(c.x + r * 0.82f, c.y + r * 0.62f);
            dl->AddRectFilled(sMin, sMax, blueF, 1.5f);
            dl->AddRect(sMin, sMax, blue, 1.5f, 0, t);
            dl->AddRectFilled(ImVec2(c.x - r * 0.54f, c.y - r * 0.30f),
                              ImVec2(c.x - r * 0.08f, c.y + r * 0.30f),
                              rgba(22, 28, 38, 235, disabled), 1.0f);
            dl->AddRectFilled(ImVec2(c.x + r * 0.12f, c.y - r * 0.30f),
                              ImVec2(c.x + r * 0.54f, c.y + r * 0.30f),
                              rgba(22, 28, 38, 235, disabled), 1.0f);
            break;
        }
        case IconId::Mode25D: {
            // Thick CNC plate with stepped pocket floor + stiffening ribs
            drawIsometricBox(dl, c, r * 0.86f, tThin, white, blueF,
                             rgba(52, 108, 175, 165, disabled),
                             rgba(36, 82, 140, 165, disabled));
            // Inner stepped floor lines
            dl->AddLine(ImVec2(c.x - r * 0.32f, c.y - r * 0.48f),
                        ImVec2(c.x + r * 0.32f, c.y - r * 0.48f), cyan, tThin);
            dl->AddLine(ImVec2(c.x, c.y - r * 0.66f),
                        ImVec2(c.x, c.y - r * 0.28f), cyan, tThin);
            break;
        }
        case IconId::LayoutTruss: {
            ImVec2 h1(c.x, c.y - r * 0.62f);
            ImVec2 h2(c.x - r * 0.64f, c.y + r * 0.52f);
            ImVec2 h3(c.x + r * 0.64f, c.y + r * 0.52f);
            dl->AddLine(h1, h2, amber, t);
            dl->AddLine(h2, h3, amber, t);
            dl->AddLine(h3, h1, amber, t);
            float hr = std::max(1.8f, r * 0.22f);
            for (const ImVec2& h : {h1, h2, h3}) {
                dl->AddCircleFilled(h, hr, rgba(20, 26, 36, 255, disabled), 12);
                dl->AddCircle(h, hr, cyan, 12, tThin);
            }
            break;
        }
        case IconId::LayoutIsogrid: {
            ImVec2 tri[3] = {
                ImVec2(c.x, c.y - r * 0.78f),
                ImVec2(c.x + r * 0.78f, c.y + r * 0.62f),
                ImVec2(c.x - r * 0.78f, c.y + r * 0.62f)
            };
            dl->AddTriangle(tri[0], tri[1], tri[2], green, t);
            ImVec2 mL((tri[0].x + tri[2].x) * 0.5f, (tri[0].y + tri[2].y) * 0.5f);
            ImVec2 mR((tri[0].x + tri[1].x) * 0.5f, (tri[0].y + tri[1].y) * 0.5f);
            ImVec2 mB((tri[1].x + tri[2].x) * 0.5f, (tri[1].y + tri[2].y) * 0.5f);
            dl->AddLine(mL, mR, cyan, tThin);
            dl->AddLine(mR, mB, cyan, tThin);
            dl->AddLine(mB, mL, cyan, tThin);
            break;
        }
        case IconId::LayoutSimp: {
            ImVec2 boxMin(c.x - r * 0.80f, c.y - r * 0.66f);
            ImVec2 boxMax(c.x + r * 0.80f, c.y + r * 0.66f);
            dl->AddRect(boxMin, boxMax, muted, 2.5f, 0, tThin);
            dl->AddCircleFilled(c, r * 0.44f, blueF, 20);
            dl->AddCircle(c, r * 0.44f, green, 20, t);
            dl->AddCircleFilled(c, r * 0.19f, amber, 14);
            break;
        }
        case IconId::AutoSync: {
            // Two mirrored L-brackets connected by a cyan sync bridge
            ImVec2 l1[6] = {
                ImVec2(c.x - r * 0.82f, c.y - r * 0.62f),
                ImVec2(c.x - r * 0.25f, c.y - r * 0.62f),
                ImVec2(c.x - r * 0.25f, c.y + r * 0.62f),
                ImVec2(c.x - r * 0.58f, c.y + r * 0.62f),
                ImVec2(c.x - r * 0.58f, c.y - r * 0.26f),
                ImVec2(c.x - r * 0.82f, c.y - r * 0.26f)
            };
            ImVec2 l2[6] = {
                ImVec2(c.x + r * 0.82f, c.y - r * 0.62f),
                ImVec2(c.x + r * 0.25f, c.y - r * 0.62f),
                ImVec2(c.x + r * 0.25f, c.y + r * 0.62f),
                ImVec2(c.x + r * 0.58f, c.y + r * 0.62f),
                ImVec2(c.x + r * 0.58f, c.y - r * 0.26f),
                ImVec2(c.x + r * 0.82f, c.y - r * 0.26f)
            };
            dl->AddPolyline(l1, 6, blue, ImDrawFlags_Closed, tThin);
            dl->AddPolyline(l2, 6, cyan, ImDrawFlags_Closed, tThin);
            dl->AddLine(ImVec2(c.x - r * 0.14f, c.y), ImVec2(c.x + r * 0.14f, c.y), green, t);
            break;
        }
        case IconId::SyncNow: {
            dl->AddCircle(c, r * 0.64f, green, 20, t);
            drawArrowHead(dl, ImVec2(c.x + r * 0.64f, c.y + r * 0.08f),
                          ImVec2(0.0f, 1.0f), r * 0.36f, r * 0.25f, cyan);
            drawArrowHead(dl, ImVec2(c.x - r * 0.64f, c.y - r * 0.08f),
                          ImVec2(0.0f, -1.0f), r * 0.36f, r * 0.25f, cyan);
            break;
        }
        case IconId::Reload: {
            const float ar = r * 0.64f;
            dl->PathArcTo(c, ar, -0.55f, 4.35f, 20);
            dl->PathStroke(blue, ImDrawFlags_None, t);
            ImVec2 tip(c.x + std::cos(-0.55f) * ar, c.y + std::sin(-0.55f) * ar);
            drawArrowHead(dl, tip, ImVec2(0.55f, 0.84f), r * 0.44f, r * 0.28f, blue);
            break;
        }
        case IconId::Remove: {
            const float d = r * 0.56f;
            dl->AddLine(ImVec2(c.x - d, c.y - d), ImVec2(c.x + d, c.y + d), red, t * 1.1f);
            dl->AddLine(ImVec2(c.x + d, c.y - d), ImVec2(c.x - d, c.y + d), red, t * 1.1f);
            break;
        }
    }
}

void showRichTooltip(const char* title, const char* shortcut, const char* details) {
    if (!title && !details) return;
    ImGui::BeginTooltip();

    if (title && title[0]) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.97f, 1.00f, 1.0f));
        ImGui::TextUnformatted(title);
        ImGui::PopStyleColor();
        if (shortcut && shortcut[0]) {
            ImGui::SameLine();
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.55f, 0.78f, 1.00f, 1.0f));
            ImGui::Text("  (%s)", shortcut);
            ImGui::PopStyleColor();
        }
    }
    if (details && details[0]) {
        ImGui::Separator();
        const float wrapWidth = std::max(240.0f, ImGui::GetFontSize() * 21.0f);
        ImGui::PushTextWrapPos(ImGui::GetCursorPos().x + wrapWidth);
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.80f, 0.85f, 0.92f, 1.0f));
        ImGui::TextUnformatted(details);
        ImGui::PopStyleColor();
        ImGui::PopTextWrapPos();
    }

    ImGui::EndTooltip();
}

bool iconButton(IconId icon,
                const char* id,
                float sizePx,
                const char* title,
                const char* shortcut,
                const char* details,
                bool active,
                ImVec4 activeCol,
                bool badgeDot) {
    ImGui::PushID(id);
    if (active) {
        ImGui::PushStyleColor(ImGuiCol_Button, activeCol);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                              ImVec4(std::min(1.0f, activeCol.x + 0.08f),
                                     std::min(1.0f, activeCol.y + 0.08f),
                                     std::min(1.0f, activeCol.z + 0.08f),
                                     1.0f));
    } else {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.16f, 0.19f, 0.25f, 0.88f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.24f, 0.30f, 0.40f, 0.96f));
    }

    bool clicked = ImGui::Button("##iconbtn", ImVec2(sizePx, sizePx));
    ImGui::PopStyleColor(2);

    const ImVec2 pMin = ImGui::GetItemRectMin();
    const ImVec2 pMax = ImGui::GetItemRectMax();
    const bool hovered = ImGui::IsItemHovered();

    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (active) {
        dl->AddRect(pMin, pMax, IM_COL32(130, 195, 255, 220), 3.0f, 0, 1.5f);
    } else if (hovered) {
        dl->AddRect(pMin, pMax, IM_COL32(110, 155, 215, 160), 3.0f, 0, 1.0f);
    }

    ImVec2 center((pMin.x + pMax.x) * 0.5f, (pMin.y + pMax.y) * 0.5f);
    drawVectorIcon(dl, icon, center, sizePx * 0.68f, false);

    if (badgeDot) {
        dl->AddCircleFilled(ImVec2(pMax.x - sizePx * 0.16f, pMin.y + sizePx * 0.16f),
                            std::max(2.5f, sizePx * 0.10f),
                            IM_COL32(250, 185, 55, 255),
                            12);
    }

    if (hovered) {
        showRichTooltip(title, shortcut, details);
    }

    ImGui::PopID();
    return clicked;
}

bool ribbonButton(IconId icon,
                  const char* id,
                  const char* line1,
                  const char* line2,
                  float uiScale,
                  const char* title,
                  const char* shortcut,
                  const char* details,
                  bool active,
                  ImVec4 activeCol,
                  const char* badgeText) {
    ImGui::PushID(id);

    const float lineH = ImGui::GetTextLineHeight();
    const float w1 = (line1 && line1[0]) ? ImGui::CalcTextSize(line1).x : 0.0f;
    const float w2 = (line2 && line2[0]) ? ImGui::CalcTextSize(line2).x : 0.0f;
    const float iconSize = 26.0f * uiScale;
    const float minW = 58.0f * uiScale;
    const float btnW = std::max(minW, std::max(w1, w2) + 16.0f * uiScale);
    const float btnH = iconSize + lineH * 2.0f + 14.0f * uiScale;

    if (active) {
        ImGui::PushStyleColor(ImGuiCol_Button, activeCol);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered,
                              ImVec4(std::min(1.0f, activeCol.x + 0.07f),
                                     std::min(1.0f, activeCol.y + 0.07f),
                                     std::min(1.0f, activeCol.z + 0.07f),
                                     1.0f));
    } else {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.14f, 0.17f, 0.22f, 0.92f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.28f, 0.38f, 0.98f));
    }

    bool clicked = ImGui::Button("##ribbonbtn", ImVec2(btnW, btnH));
    ImGui::PopStyleColor(2);

    const ImVec2 pMin = ImGui::GetItemRectMin();
    const ImVec2 pMax = ImGui::GetItemRectMax();
    const bool hovered = ImGui::IsItemHovered();

    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (active) {
        dl->AddRect(pMin, pMax, IM_COL32(125, 195, 255, 235), 4.0f, 0, 1.4f);
        // SolidWorks CommandManager bottom accent strip
        dl->AddRectFilled(ImVec2(pMin.x + 3.0f, pMax.y - 3.0f * uiScale),
                          ImVec2(pMax.x - 3.0f, pMax.y),
                          IM_COL32(95, 195, 255, 255), 1.0f);
    } else if (hovered) {
        dl->AddRect(pMin, pMax, IM_COL32(110, 155, 215, 170), 4.0f, 0, 1.0f);
    }

    ImVec2 iconCenter((pMin.x + pMax.x) * 0.5f, pMin.y + 5.0f * uiScale + iconSize * 0.5f);
    drawVectorIcon(dl, icon, iconCenter, iconSize, false);

    if (badgeText && badgeText[0]) {
        ImVec2 bs = ImGui::CalcTextSize(badgeText);
        ImVec2 bMax(pMax.x - 3.0f * uiScale, pMin.y + bs.y + 4.0f * uiScale);
        ImVec2 bMin(bMax.x - bs.x - 7.0f * uiScale, pMin.y + 2.0f * uiScale);
        dl->AddRectFilled(bMin, bMax, IM_COL32(36, 130, 82, 235), 3.0f);
        dl->AddText(ImVec2(bMin.x + 3.5f * uiScale, bMin.y + 1.0f * uiScale),
                    IM_COL32(240, 252, 245, 255), badgeText);
    }

    const float textTop = pMin.y + 7.0f * uiScale + iconSize;
    const ImU32 textCol = active ? IM_COL32(255, 255, 255, 255) : IM_COL32(224, 232, 242, 255);
    if (line1 && line1[0]) {
        dl->AddText(ImVec2((pMin.x + pMax.x - w1) * 0.5f, textTop), textCol, line1);
    }
    if (line2 && line2[0]) {
        dl->AddText(ImVec2((pMin.x + pMax.x - w2) * 0.5f, textTop + lineH), textCol, line2);
    }

    if (hovered) {
        showRichTooltip(title, shortcut, details);
    }

    ImGui::PopID();
    return clicked;
}

void ribbonSeparator(float heightPx) {
    ImVec2 pos = ImGui::GetCursorScreenPos();
    ImGui::Dummy(ImVec2(7.0f, heightPx));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    float x = pos.x + 3.0f;
    dl->AddLine(ImVec2(x, pos.y + 3.0f), ImVec2(x, pos.y + heightPx - 3.0f),
                IM_COL32(115, 132, 160, 110), 1.0f);
}

ParamDefaultAction paramDefaultMenu(const char* paramId,
                                    const char* displayName,
                                    bool hasUserDefault,
                                    const char* userDefaultSummary,
                                    const char* systemDefaultSummary,
                                    bool allowPrevItemRightClick) {
    const bool prevRightClicked = allowPrevItemRightClick && ImGui::IsItemClicked(ImGuiMouseButton_Right);

    ImGui::SameLine(0.0f, 4.0f);
    ImGui::PushID(paramId);

    const float frameH = ImGui::GetFrameHeight();
    const float btnW = std::max(16.0f, frameH * 0.72f);

    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.24f, 0.30f, 0.42f, 0.72f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.28f, 0.38f, 0.56f, 0.90f));
    bool clicked = ImGui::Button("##pdef_btn", ImVec2(btnW, frameH));
    ImGui::PopStyleColor(3);

    const ImVec2 pMin = ImGui::GetItemRectMin();
    const ImVec2 pMax = ImGui::GetItemRectMax();
    const bool hovered = ImGui::IsItemHovered();
    const bool popupOpen = ImGui::IsPopupOpen("##pdef_menu");

    if (clicked || prevRightClicked) {
        ImGui::OpenPopup("##pdef_menu");
    }

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float cx = (pMin.x + pMax.x) * 0.5f;
    const float cy = (pMin.y + pMax.y) * 0.5f;
    const float dotGap = std::max(3.2f, frameH * 0.21f);
    const float dotR = std::max(1.25f, frameH * 0.068f);
    const ImU32 dotCol = (hasUserDefault || hovered || popupOpen)
                             ? IM_COL32(72, 168, 255, 255)
                             : IM_COL32(150, 162, 180, 185);
    dl->AddCircleFilled(ImVec2(cx, cy - dotGap), dotR, dotCol, 10);
    dl->AddCircleFilled(ImVec2(cx, cy),          dotR, dotCol, 10);
    dl->AddCircleFilled(ImVec2(cx, cy + dotGap), dotR, dotCol, 10);

    if (hovered && !popupOpen) {
        char tip[384];
        if (hasUserDefault && userDefaultSummary && userDefaultSummary[0]) {
            std::snprintf(tip, sizeof(tip),
                          tr("User Default: %s\nClick or right-click to update or reset."),
                          userDefaultSummary);
        } else if (systemDefaultSummary && systemDefaultSummary[0]) {
            std::snprintf(tip, sizeof(tip),
                          tr("System Default: %s\nClick or right-click to save current value as User Default."),
                          systemDefaultSummary);
        } else {
            std::snprintf(tip, sizeof(tip),
                          "%s", tr("Click or right-click to Save as User Default or Reset."));
        }
        showRichTooltip(displayName ? displayName : tr("Parameter Defaults"), tr("Click"), tip);
    }

    ParamDefaultAction action = ParamDefaultAction::None;
    if (ImGui::BeginPopup("##pdef_menu")) {
        if (ImGui::MenuItem((std::string(tr("Save as User Default")) + "###pdef_save").c_str())) {
            action = ParamDefaultAction::SaveAsUserDefault;
        }
        if (ImGui::MenuItem((std::string(tr("Reset to User Default")) + "###pdef_ru").c_str(), userDefaultSummary, false, hasUserDefault)) {
            action = ParamDefaultAction::ResetToUserDefault;
        }
        if (ImGui::MenuItem((std::string(tr("Reset to System Default")) + "###pdef_rs").c_str(), systemDefaultSummary)) {
            action = ParamDefaultAction::ResetToSystemDefault;
        }
        ImGui::EndPopup();
    }

    ImGui::PopID();
    return action;
}

} // namespace bto::ui
