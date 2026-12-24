#ifndef SIMPLE_SKETCH_DIMENSIONALCONSTRAINTS_H
#define SIMPLE_SKETCH_DIMENSIONALCONSTRAINTS_H

#include "../ConstraintTypes.h"
#include <functional>
#include <string>

class ShapeBox;

class DimensionalConstraints {
public:
    static bool addLength(ShapeBox* box, Shape* line, double value);
    static bool addRadius(ShapeBox* box, Shape* circleShape, double value);
    // Elipsin yarı ekseni: GC_RADIUS + gripA = RX_POINT / RY_POINT (çözücü kanalı 2 / 3).
    static bool addEllipseAxis(ShapeBox* box, Shape* ellipse, ShapeType axis, double value);
    static bool isEllipseAxisLocked(const ShapeBox* box, Shape* ellipse, ShapeType axis);
    // axisRef: b == nullptr iken ikinci tarafın ne olduğunu söyler — CMC_GRIP/CMC_ORIGIN
    // orijine mesafe (eski davranış), CMC_AXIS_X / CMC_AXIS_Y ilgili eksene mesafe.
    static bool addDistance(ShapeBox* box, Shape* a, ShapeType gripA, Shape* b, ShapeType gripB,
                            GeometricConstraintType distType, double value,
                            CoincidentMasterCategory axisRef = CMC_GRIP);
    static bool isRadiusLocked(const ShapeBox* box, Shape* shape);
    static bool addFixedPoint(ShapeBox* box, Shape* shape, ShapeType grip, double x, double y);
    // Ölçü düzenlemesinin adım adım denemesine ayrılan süre (ms); testler değiştirebilir.
    static int continuationBudgetMs;
    // Doğrudan deneme tutmayan bir değişikliği from → to uyarlamalı adımlarla dener.
    // Varılamazsa geometri ve kısıtlar geri döner, `failure` (süre dolduysa süre mesajı) bildirilir.
    // maxStep > 0: adım büyüklüğü bu değeri (ölçü biriminde) AŞMAZ — mekanizmada büyük adım Newton'u başka bir DALA
    // atlatabilir (süreklilik kaybı); küçük adımlar sürüklemeyi taklit eder ve sürekli dalı izler.
    // outLimit (Yarıçap, 2026-12-21): verilirse varılamayan yönde SINIR aranır — son adımlar kLimitStep'e kadar inceltilir ve
    // ulaşılabilen son değer yazılır. Değer iki yönde de oynamıyorsa (başka kısıtlar kilitliyor) yazılmaz. Süre dolduysa
    // (outTimedOut) varılan değer yazılır; o KESİN sınır değildir.
    static bool stepToValue(ShapeBox* box, Shape* a, Shape* b, double from, double to,
                            const std::string& failure, const std::function<bool(double)>& add,
                            bool* outTimedOut = nullptr, double maxStep = 0.0, double* outLimit = nullptr);

    // Reddedilmiş bir ölçü düzenlemesinin İKİNCİ denemesi: alt-graftaki pahlar köşe açısını
    // kilitlemesin, KESME MESAFESİNİ korusun (kullanıcı kararı 2026-11-12). `attempt` düzenlemeyi
    // yeniden dener; başarılıysa pahların boy + açı kısıtları yeni geometriden Pah aracının kendi
    // kurulum çağrılarıyla yeniden kurulur. Pah yoksa ya da yine olmazsa false (sahne değişmez).
    static bool retryWithChamfersRelaxed(ShapeBox* box, Shape* a, Shape* b,
                                         const std::function<bool()>& attempt);

private:
    // Tek çözüm denemesi; yukarıdaki genel girişler gerekirse bunları adım adım çağırır.
    static bool addLengthOnce(ShapeBox* box, Shape* line, double value);
    static bool addRadiusOnce(ShapeBox* box, Shape* circleShape, double value);
    static bool addEllipseAxisOnce(ShapeBox* box, Shape* ellipse, ShapeType axis, double value);
    static bool addDistanceOnce(ShapeBox* box, Shape* a, ShapeType gripA, Shape* b, ShapeType gripB,
                                GeometricConstraintType distType, double value, CoincidentMasterCategory axisRef);
};

#endif // SIMPLE_SKETCH_DIMENSIONALCONSTRAINTS_H
