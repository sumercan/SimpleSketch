//
// Created by sumercan on 26.01.2026.
//

#ifndef SIMPLE_SKETCH_ARC_H
#define SIMPLE_SKETCH_ARC_H

#include <vector>
#include "Shape.h"
#include "Point.h"

class Basic_Arc : public BasicShape {
private:
    double centerX, centerY; // merkez noktası
    double startX, startY, endX, endY; // başlangıç ve bitiş noktaları
    double radius;
    double startAngle, endAngle, sweepAngle; // yayın başlangıç ve bitiş açısı
    float thickness = 1.0f;
    int gpuSegments = 10;   // ekrandaki parça sayısı (dosyaya yazılmaz; bkz. BasicShape::curveSegments)
    std::vector<float> buildVertices() const;
    float r, g, b;
    bool isFullCircle;
    // Vertex/normal sayısını da tutalım ki glBufferSubData'da boyut bilelim
    int currentVertexCount = 0;
    void initGPU();

public:
    // Constructor'da noktaları alıp açıları hesaplayacağız
    Basic_Arc(double cx, double cy, double sx, double sy, double ex, double ey,
        float thickness, float r, float g, float b);
    void setupGPU() override;
    void clearGPU() override;
    void draw(GLuint shaderID) override;

    [[nodiscard]] double getStartX() const{return startX;}
    [[nodiscard]] double getStartY() const{return startY;}
    [[nodiscard]] double getEndX() const{return endX;}
    [[nodiscard]] double getEndY() const{return endY;}
    [[nodiscard]] double getCenterX() const{return centerX;}
    [[nodiscard]] double getCenterY() const{return centerY;}
    [[nodiscard]] double getStartAngle() const{return startAngle;}
    [[nodiscard]] double getEndAngle() const{return endAngle;}
    [[nodiscard]] double getSweepAngle() const{return sweepAngle;}
    [[nodiscard]] double getRadius() const{return radius;}
    [[nodiscard]] bool is_fullCircle() const{return isFullCircle;}
    void setStartX(double _sX){startX = _sX;}
    void setStartY(double _sY){startY = _sY;}
    void setEndX(double _eX){endX = _eX;}
    void setEndY(double _eY){endY = _eY;}
    void setCenterX(double _cX){centerX = _cX;}
    void setCenterY(double _cY){centerY = _cY;}
    void setStartAngle(double _sAngle){startAngle = _sAngle;}
    void setEndAngle(double _eAngle){endAngle = _eAngle;}
    void setSweepAngle(double _sweepAngle){sweepAngle = _sweepAngle;}
    void setRadius(double _radius){radius = _radius;}
    SelectionResult hitTest(float worldX, float worldY, float tolerance) override;
    [[nodiscard]] int getGpuSegments() const { return gpuSegments; }
    void updateGeometry(double cx, double cy, double _r, double sa, double sw);
};


class Arc : public Shape {
private:
    double centerX, centerY; // merkez noktası
    double startX, startY, endX, endY; // başlangıç ve bitiş noktaları
    double radius;
    double startAngle, endAngle, sweepAngle;
    float thickness;
    float r, g, b;
    bool isFullCircle;

public:
    // Constructor'da noktaları alıp açıları hesaplayacağız
    Arc(double cx, double cy, double sx, double sy, double ex, double ey,
        float thickness, float r, float g, float b);
    ~Arc() override;
    Basic_Arc* body;
    Basic_Point* startPoint;
    Basic_Point* endPoint;
    Basic_Point* centerPoint;
    void setupGPU() override;
    void clearGPU() override;
    void draw(GLuint shaderID) override;
    [[nodiscard]] double getCenterX() const{return centerX;}
    [[nodiscard]] double getCenterY() const{return centerY;}
    [[nodiscard]] double getRadius() const{return radius;}
    // Kırpma (trim) gibi "şekli sil + parçalarını yeniden oluştur" işlemleri
    // orijinal görsel özellikleri korumak için bunlara ihtiyaç duyar.
    [[nodiscard]] float getThickness() const{return thickness;}
    [[nodiscard]] float getR() const{return r;}
    [[nodiscard]] float getG() const{return g;}
    [[nodiscard]] float getB() const{return b;}
    SelectionResult hitTest(float worldX, float worldY, float tolerance) override;
    void updateFromGrip(ShapeType part, double newX, double newY,
                        double offX, double offY) override;
    void updateAllPoints() ;
    // Merkez ve açıları koruyarak sadece yarıçapı değiştirir (teğet kısıtlaması için)
    void setRadiusKeepingAngles(double newRadius);
    // Başlangıç açısını koruyarak süpürme açısını değiştirir (Açı kısıtlaması için,
    // radyan cinsinden) — setRadiusKeepingAngles ile aynı desen.
    void setSweepAngleKeepingStart(double newSweepRad);
    // BİTİŞ açısını (startAngle + sweepAngle) koruyarak süpürme açısını değiştirir:
    // yeni start = eski start + eski sweep − yeni sweep. Yayın kendi açısı verilirken bitiş
    // ucu bir şeye bağlı, başlangıç ucu serbestse kullanılır (kullanıcı kararı 2026-12-07).
    void setSweepAngleKeepingEnd(double newSweepRad);
    // SÜPÜRME açısını (yayın kendi uzunluğunu) koruyarak yayı merkezi etrafında
    // DÖNDÜRÜR. Çözücünün DÖRDÜNCÜ kanalı bunu yazar
    // (bkz. ConstraintSolver::liveChannel / commitConstraintSystem).
    void setStartAngleKeepingSweep(double newStartRad);
    // Çözücü kanalının okunması için. `body`'deki değerle aynıdır (updateAllPoints
    // ikisini birlikte günceller); buradan okumak dolaylı erişimi azaltıyor.
    [[nodiscard]] double getStartAngle() const { return startAngle; }
    [[nodiscard]] double getSweepAngle() const { return sweepAngle; }
    // DİKKAT: bu sınıfın kendi `isFullCircle` alanı constructor'da false'a
    // kurulup BİR DAHA GÜNCELLENMİYOR — gerçeğin kaynağı `body`. Tam dairenin
    // başlangıç açısı GEOMETRİK OLARAK ANLAMSIZDIR (hiçbir residual ona bağlı
    // olamaz), bu yüzden çözücü ona dördüncü kanalı VERMEZ.
    [[nodiscard]] bool isWholeCircle() const { return body->is_fullCircle(); }

    bool isSelected() const override {
        bool selected = body->isSelected || centerPoint->isSelected;
        if (startPoint) selected = selected || startPoint->isSelected;
        if (endPoint) selected = selected || endPoint->isSelected;
        return selected;
    }
    ShapeType selectedPart() const override {
        if (body->isSelected) return BODY_ARC;   // gövde varsa TÜM şekil kastediliyor
        // Tam dairede startPoint/endPoint YOKTUR (nullptr) — bkz. is_fullCircle.
        if (startPoint && startPoint->isSelected) return START_POINT;
        if (endPoint && endPoint->isSelected)     return END_POINT;
        if (centerPoint->isSelected)              return CENTER_POINT_ARC;
        return NONE;
    }
    void clearSelection() override {
        body->isSelected = false;
        centerPoint->isSelected = false;
        if (startPoint) startPoint->isSelected = false;
        if (endPoint) endPoint->isSelected = false;
    }

    json toJson() const override;
    static Arc* fromJson(const json& j);

    IntersectionData getIntersectionData() const override;
    void getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const override;
};


#endif //SIMPLE_SKETCH_ARC_H
