#ifndef SIMPLE_SKETCH_MODEDISPATCHER_H
#define SIMPLE_SKETCH_MODEDISPATCHER_H

#include "../ShapeBox.h"
#include <GLES3/gl3.h>

class GLESRenderer;

#include <functional>

class ModeDispatcher {
public:
    static bool handleIntersectionMode(GLESRenderer* r, int action, float worldX, float worldY);
    static bool handleCoincidentMode(GLESRenderer* r, int action, float worldX, float worldY);
    static bool handleGeometricConstraintMode(GLESRenderer* r, float worldX, float worldY, GeometricConstraintType gcType);
    static bool handlePairConstraintMode(GLESRenderer* r, float worldX, float worldY, GeometricConstraintType gcType);
    static bool handleDimensionShapeMode(GLESRenderer* r, float worldX, float worldY, GeometricConstraintType gcType);
    static bool handleDimensionPairMode(GLESRenderer* r, float worldX, float worldY, GeometricConstraintType gcType);
    static bool handleLengthMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleAngleMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleTrimMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleExtendMode(GLESRenderer* r, float worldX, float worldY);
    static bool handlePointOnShapeMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleFixedPointMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleFilletMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleChamferMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleOffsetMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleMirrorMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleSymmetricMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleArrayMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleRotateMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleScaleMode(GLESRenderer* r, float worldX, float worldY);
    static bool handleBoxSelectMode(GLESRenderer* r, int action, float worldX, float worldY);
    static bool handleDeleteConstraintMode(GLESRenderer* r, float worldX, float worldY);

    static void processPendingUpdates(GLESRenderer* r);
    // Kırpma hedefi: dokunuş koordinatındaki en yakın eğri GÖVDESİ (handleTrimMode ile AYNI kural). GL thread'i,
    // kuyruktaki dokunuşu önceki kırpmalardan SONRA yeniden çözmek için kullanır (şekil silinmiş / bölünmüş olabilir).
    static Shape* resolveTrimTarget(GLESRenderer* r, float worldX, float worldY);
    static Shape* resolveExtendTarget(GLESRenderer* r, float worldX, float worldY);   // Uzat için aynı

private:
    // Grip-öncelikli modların (Çakışıklık / Sabit Nokta / Simetri /
    // Nokta-Şekil-Üzerinde) ORTAK nokta seçme döngüsü. Gövde hit'lerini atlar,
    // tolerans içindeki grip'lerden EN YAKINI'nı döndürür. Tolerans içinde hiç
    // grip yok ama bir gövde varsa `bodyOnlyHit` true olur — bu bir ıska DEĞİL,
    // "yakınım ama tam isabet etmedim" demektir. Gerekçesi .cpp'de.
    // Gövde seçen modlar: `accept`'ten geçen isabetler arasından GÖVDESİ en yakın olan.
    static std::function<bool(const SelectionResult&)> curveBodyUnderFinger(GLESRenderer* r, float worldX,
                                                                            float worldY, float tolerance);
    static SelectionResult findNearestBodyHit(GLESRenderer* r, float worldX, float worldY, float tolerance,
                                              const std::function<bool(const SelectionResult&)>& accept);
    static SelectionResult findNearestGripSkippingBodies(GLESRenderer* r, float worldX, float worldY,
                                                         float tolerance, bool& bodyOnlyHit);
};

#endif // SIMPLE_SKETCH_MODEDISPATCHER_H
