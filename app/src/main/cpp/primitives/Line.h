//
// Created by sumercan on 24.01.2026.
//

#ifndef SIMPLE_SKETCH_LINE_H
#define SIMPLE_SKETCH_LINE_H

#include "Shape.h"
#include "Point.h"

class Basic_Line : public BasicShape {
private:
    double x1, y1, x2, y2; // konum bilgileri
    float r, g, b; // renk bilgileri
    float thickness; // çizgi kalınlığı
    void initGPU();

public:
    Basic_Line(double x1, double y1, double x2, double y2, float thickness, float r, float g, float b);
    void setupGPU() override;
    void clearGPU() override;
    void draw(GLuint shaderID) override;
    SelectionResult hitTest(float worldX, float worldY, float tolerance) override;
    void updateGeometry(double _x1, double _y1, double _x2, double _y2);
};

class Line : public Shape {
private:

public:
    double x1, y1, x2, y2; // konum bilgileri
    float r, g, b; // renk bilgileri
    float thickness; // çizgi kalınlığı
    // Pah (Chamfer) aracının oluşturduğu köşe-kesme çizgisi mi? Aynı köşeye tekrar
    // pah uygulandığında ESKİ pah çizgisini bulup değiştirmek için gereken ayırt
    // edici işaret (Fillet'in GC_TANGENT çiftini kullanmasıyla aynı amaç — burada
    // öyle bir kısıtlama türü yok, bu yüzden ayrı bir bayrak).
    bool isChamferEdge = false;

    Line(double x1, double y1, double x2, double y2, float thickness, float r, float g, float b);
    ~Line() override;
    Basic_Point* startPoint;
    Basic_Point* endPoint;
    Basic_Line* body;
    void setupGPU() override;
    void clearGPU() override;
    void draw(GLuint shaderID) override;
    SelectionResult hitTest(float worldX, float worldY, float tolerance) override;
    void updateFromGrip(ShapeType part, double newX, double newY,
                        double offX = 0.0, double offY = 0) override;
    void updateGrip(ShapeType part, double newX, double newY);

    bool isSelected() const override {
        return body->isSelected || startPoint->isSelected || endPoint->isSelected;
    }
    ShapeType selectedPart() const override {
        if (body->isSelected)       return BODY_LINE;   // gövde varsa TÜM şekil kastediliyor
        if (startPoint->isSelected) return START_POINT;
        if (endPoint->isSelected)   return END_POINT;
        return NONE;
    }
    void clearSelection() override {
        body->isSelected = false;
        startPoint->isSelected = false;
        endPoint->isSelected = false;
    }

    json toJson() const override;
    static Line* fromJson(const json& j);

    IntersectionData getIntersectionData() const override;
    void getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const override;
};


#endif //SIMPLE_SKETCH_LINE_H
