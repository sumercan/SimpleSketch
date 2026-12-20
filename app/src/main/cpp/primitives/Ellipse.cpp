#include "Ellipse.h"
#include "Point.h"
#include "Utils.h"
#include <vector>
#include <cmath>
#include <algorithm>

static const double kMinAxis = 1.0;

// Basic_Ellipse ────────────────────────────────────────────────────────────────

Basic_Ellipse::Basic_Ellipse(double cx, double cy, double rx, double ry, float thickness,
                             int segments, float r, float g, float b) {
    this->cx = cx; this->cy = cy; this->rx = rx; this->ry = ry;
    this->thickness = thickness;
    this->segments = segments;
    this->gpuSegments = segments > 0 ? segments : 1;
    this->r = r; this->g = g; this->b = b;
    this->shape_type = ShapeType::BODY_ELLIPSE;
}

// Parametrik elips (cx+rx*cosθ, cy+ry*sinθ) — teğet vektörü (-rx*sinθ, ry*cosθ),
// dışa bakan normal bunun -90° döndürülmüşü: (ry*cosθ, rx*sinθ), normalize edilir
// (Ring'in aksine normal θ ile AYNI yönde DEĞİL — rx≠ry olduğunda radyal yön ile
// gerçek dışa-normal farklı doğrultudadır, bu yüzden basitçe (cosθ,sinθ) KULLANILAMAZ).
std::vector<float> Basic_Ellipse::buildVertices() const {
    std::vector<float> vertices;
    vertices.reserve((gpuSegments + 1) * 16);
    for (int i = 0; i <= gpuSegments; i++) {
        const double angle = 2.0 * M_PI * i / gpuSegments;
        const double cosA = cos(angle), sinA = sin(angle);
        const float vx = (float)(cx + rx * cosA);
        const float vy = (float)(cy + ry * sinA);
        float nx = (float)(ry * cosA), ny = (float)(rx * sinA);
        const float nlen = std::sqrt(nx * nx + ny * ny);
        if (nlen > 1e-6f) { nx /= nlen; ny /= nlen; }
        vertices.insert(vertices.end(), {vx, vy, 0.0f, r, g, b, nx, ny});
        vertices.insert(vertices.end(), {vx, vy, 0.0f, r, g, b, -nx, -ny});
    }
    return vertices;
}

void Basic_Ellipse::initGPU() {
    releaseGPU();   // önceki VAO / VBO (bu bağlamınsa) silinir — bkz. BasicShape::releaseGPU

    const std::vector<float> vertices = buildVertices();

    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    stampGPU();
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, (int) vertices.size() * (int) sizeof(float), vertices.data(), GL_DYNAMIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*) nullptr);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glBindVertexArray(0);
}

void Basic_Ellipse::setupGPU() { this->initGPU(); }

void Basic_Ellipse::clearGPU() {
    releaseGPU();
}

void Basic_Ellipse::draw(GLuint shaderID) {
    const int n = curveSegments(std::max(std::fabs(rx), std::fabs(ry)), 2.0 * M_PI, segments, gpuSegments);
    if (n != gpuSegments && VBO != 0) {
        gpuSegments = n;
        const std::vector<float> vertices = buildVertices();
        glBindBuffer(GL_ARRAY_BUFFER, VBO);
        glBufferData(GL_ARRAY_BUFFER, (int) vertices.size() * (int) sizeof(float), vertices.data(), GL_DYNAMIC_DRAW);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
    }
    glUniform1i(glGetUniformLocation(shaderID, "uIsSelected"), isSelected);
    glUniform1i(glGetUniformLocation(shaderID, "uIsConstrained"), parent && parent->isFullyConstrained);
    glUniform1i(glGetUniformLocation(shaderID, "uIsConstruction"), parent && parent->isConstruction);
    glBindVertexArray(this->VAO);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, (gpuSegments + 1) * 2);
    glBindVertexArray(0);
}

// Tam elips denklemi yerine (kalınlık payı için) yaklaşık bir kontrol: dünya
// koordinatını elips-yerel çerçeveye normalize edip ((x-cx)/rx)²+((y-cy)/ry)²=1
// yüzeyine ne kadar yakın olduğuna bakılıyor — Ring'in radyal-mesafe testinin
// eksen-ölçekli genellemesi.
SelectionResult Basic_Ellipse::hitTest(float worldX, float worldY, float tolerance) {
    SelectionResult result;
    double safeRx = std::max(rx, 0.1), safeRy = std::max(ry, 0.1);
    double nx = (worldX - cx) / safeRx;
    double ny = (worldY - cy) / safeRy;
    double paramDist = std::sqrt(nx * nx + ny * ny); // 1.0 = tam üzerinde
    // Yerel ölçekte toleransı en küçük eksene göre (en sıkı durum) dünya birimine çevir.
    double tolParam = tolerance / std::min(safeRx, safeRy);
    if (std::fabs(paramDist - 1.0) <= tolParam) {
        result.bShape = this;
        result.part = ShapeType::BODY_ELLIPSE;
        return result;
    }
    return result;
}

void Basic_Ellipse::updateGeometry(double newCx, double newCy, double newRx, double newRy) {
    this->cx = newCx; this->cy = newCy; this->rx = newRx; this->ry = newRy;

    const std::vector<float> vertices = buildVertices();

    if (VBO != 0) {
        glBindBuffer(GL_ARRAY_BUFFER, VBO);
        glBufferSubData(GL_ARRAY_BUFFER, 0, (int) vertices.size() * (int) sizeof(float), vertices.data());
        glBindBuffer(GL_ARRAY_BUFFER, 0);
    }
}

// Ellipse ────────────────────────────────────────────────────────────────────

Ellipse::Ellipse(double cx, double cy, double rx, double ry, float thickness, int segments,
                 float r, float g, float b) {
    this->cx = cx; this->cy = cy; this->rx = rx; this->ry = ry;
    this->thickness = thickness;
    this->segments = segments;
    this->r = r; this->g = g; this->b = b;

    this->body = new Basic_Ellipse(cx, cy, rx, ry, thickness, segments, r, g, b);
    this->body->shape_type = ShapeType::BODY_ELLIPSE;
    this->body->parent = this;

    this->centerPoint = new Basic_Point(cx, cy, r, g, b, thickness);
    this->centerPoint->shape_type = ShapeType::CENTER_POINT_ELLIPSE;
    this->centerPoint->parent = this;

    this->rxPoint = new Basic_Point(cx + rx, cy, r, g, b, thickness);
    this->rxPoint->shape_type = ShapeType::RX_POINT;
    this->rxPoint->parent = this;

    this->ryPoint = new Basic_Point(cx, cy + ry, r, g, b, thickness);
    this->ryPoint->shape_type = ShapeType::RY_POINT;
    this->ryPoint->parent = this;
}

Ellipse::~Ellipse() {
    delete centerPoint;
    delete rxPoint;
    delete ryPoint;
    delete body;
}

void Ellipse::setupGPU() {
    body->setupGPU();
    centerPoint->setupGPU();
    rxPoint->setupGPU();
    ryPoint->setupGPU();
}

void Ellipse::clearGPU() {
    body->clearGPU();
    centerPoint->clearGPU();
    rxPoint->clearGPU();
    ryPoint->clearGPU();
}

void Ellipse::draw(GLuint shaderID) {
    body->draw(shaderID);
    centerPoint->draw(shaderID);
    rxPoint->draw(shaderID);
    ryPoint->draw(shaderID);
}

// Öncelik: merkez/rx/ry grip'leri gövdeden ÖNCE (Ring/Arc ile aynı desen).
SelectionResult Ellipse::hitTest(float worldX, float worldY, float tolerance) {
    // Gizli yardımcı geometri seçilemez: görünmeyen bir şeyi tutup sürüklemek
    // ya da silmek kullanıcı için sebepsiz bir sürpriz olurdu (bkz.
    // Shape::showConstruction). Tek choke point: her mod bu yoldan geçiyor.
    if (!isVisible()) return SelectionResult{};
    SelectionResult result = centerPoint->hitTest(worldX, worldY, tolerance);
    if (result.part != ShapeType::NONE) {
        result.bShape = centerPoint;
        result.part = ShapeType::CENTER_POINT_ELLIPSE;
        return result;
    }
    result = rxPoint->hitTest(worldX, worldY, tolerance);
    if (result.part != ShapeType::NONE) {
        result.bShape = rxPoint;
        result.part = ShapeType::RX_POINT;
        return result;
    }
    result = ryPoint->hitTest(worldX, worldY, tolerance);
    if (result.part != ShapeType::NONE) {
        result.bShape = ryPoint;
        result.part = ShapeType::RY_POINT;
        return result;
    }
    result = body->hitTest(worldX, worldY, tolerance);
    if (result.part != ShapeType::NONE) {
        result.bShape = body;
        result.part = ShapeType::BODY_ELLIPSE;
        return result;
    }
    return result;
}

void Ellipse::updateFromGrip(ShapeType part, double newX, double newY, double offX, double offY) {
    if (part == ShapeType::CENTER_POINT_ELLIPSE) {
        this->cx = newX + offX; this->cy = newY + offY;
        body->updateGeometry(cx, cy, rx, ry);
        centerPoint->updatePosition(cx, cy);
        rxPoint->updatePosition(cx + rx, cy);
        ryPoint->updatePosition(cx, cy + ry);
    } else if (part == ShapeType::BODY_ELLIPSE) {
        // Gövdeden tutmak TÜM şekli öteler (Line/Arc'ın BODY_* davranışıyla aynı) —
        // rx/ry'ye ayrı grip'ler verildiğinden Ring'in "gövde=yarıçap" istisnasına
        // GEREK YOK, tutarlı bir "gövde=taşıma" kuralı izlenebiliyor.
        this->cx = newX + offX; this->cy = newY + offY;
        body->updateGeometry(cx, cy, rx, ry);
        centerPoint->updatePosition(cx, cy);
        rxPoint->updatePosition(cx + rx, cy);
        ryPoint->updatePosition(cx, cy + ry);
    } else if (part == ShapeType::RX_POINT) {
        this->rx = std::max(std::fabs(newX - cx), kMinAxis);
        body->updateGeometry(cx, cy, rx, ry);
        rxPoint->updatePosition(cx + rx, cy);
    } else if (part == ShapeType::RY_POINT) {
        this->ry = std::max(std::fabs(newY - cy), kMinAxis);
        body->updateGeometry(cx, cy, rx, ry);
        ryPoint->updatePosition(cx, cy + ry);
    }
}

json Ellipse::toJson() const {
    json j;
    j["type"] = "Ellipse";
    j["cx"] = cx; j["cy"] = cy; j["rx"] = rx; j["ry"] = ry;
    j["thickness"] = thickness;
    j["segments"] = segments;
    j["r"] = r; j["g"] = g; j["b"] = b;
    j["isConstruction"] = isConstruction;
    return j;
}

Ellipse* Ellipse::fromJson(const json& j) {
    return new Ellipse(j["cx"].get<double>(), j["cy"].get<double>(), j["rx"].get<double>(), j["ry"].get<double>(), j["thickness"], j["segments"],
                       j["r"], j["g"], j["b"]);
}

IntersectionData Ellipse::getIntersectionData() const {
    IntersectionData d;
    d.category = CAT_ELLIPSE;
    d.ellipse = { cx, cy, rx, ry };
    return d;
}

void Ellipse::getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const {
    outBodies.push_back(body);
    outPoints.push_back(centerPoint);
    outPoints.push_back(rxPoint);
    outPoints.push_back(ryPoint);
}
