//
// Created by sumercan on 24.01.2026.
//

#ifndef SIMPLE_SKETCH_POINT_H
#define SIMPLE_SKETCH_POINT_H


#include "Shape.h"
#include <vector>

// Point sınıfı için body olacak class
class Basic_Point: public BasicShape{
private:
    double x,y; float r,g,b, size; // çizim için gerekli pozisyon, renk ve kalınlık bilgileri
    void initGPU(); // setupGPU sanal fonksiyonu içerisinde çağıracağız
public:
    Basic_Point(double x, double y, float r, float g, float b, float s);
    void setupGPU() override;
    void clearGPU() override;
    void draw(GLuint shaderID) override;
    SelectionResult hitTest(float worldX, float worldY, float tolerance) override;
    void updatePosition(double newX, double newY); // Yeni metod
    // Rengi CPU tarafında değiştirir — GL çağrısı YAPMAZ (çağıran dokunma
    // thread'inde olabilir; bkz. ShapeRepository::applyUserPointColor). Yeni renk
    // GPU'ya bir sonraki `setupGPU()`/`updatePosition()` ile yazılır.
    void setColorNoGPU(float nr, float ng, float nb) { r = nr; g = ng; b = nb; }
};

class Point: public Shape{
private:

public:
    double x,y; float r,g,b, size;
    Point(double x, double y, float r, float g, float b, float s);
    ~Point() override;
    Basic_Point* body;
    void setupGPU() override;
    void clearGPU() override;
    void draw(GLuint shaderID) override;
    SelectionResult hitTest(float worldX, float worldY, float tolerance) override;
    void updateFromGrip(ShapeType part, double newX, double newY,
                        double offX = 0.0, double offY = 0.0) override;

    bool isSelected() const override { return body->isSelected; }
    ShapeType selectedPart() const override {
        return body->isSelected ? BODY_POINT : NONE;
    }
    void clearSelection() override { body->isSelected = false; }

    json toJson() const override;
    static Point* fromJson(const json& j);

    IntersectionData getIntersectionData() const override;
    void getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const override;
    };

#endif //SIMPLE_SKETCH_POINT_H
