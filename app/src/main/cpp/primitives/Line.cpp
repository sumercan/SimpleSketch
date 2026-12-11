//
// Created by sumercan on 24.01.2026.
//

#include "Line.h"
#include <math.h>

// Constructor
Basic_Line::Basic_Line(double x1, double y1, double x2, double y2, float thickness, float r, float g, float b){
    this->x1 = x1;
    this->y1 = y1;
    this->x2 = x2;
    this->y2 = y2;
    this->r = r;
    this->g = g;
    this->b = b;
    this->thickness = thickness;

    this->shape_type = ShapeType::BODY_LINE;
}

// GPU verilerini hazırla ve GPU'ya gönder
void Basic_Line::initGPU() {
    releaseGPU();   // önceki VAO / VBO (bu bağlamınsa) silinir — bkz. BasicShape::releaseGPU

    double dx = x2 - x1;
    double dy = y2 - y1;
    double len = sqrt(dx * dx + dy * dy);
    float nx = (float)(-dy / len);
    float ny = (float)(dx / len);

    const float fx1 = (float)x1, fy1 = (float)y1, fx2 = (float)x2, fy2 = (float)y2;

    float vertices[] = {
            // x,  y,  z,   r, g, b,   nx,   ny
            fx1, fy1, 0.0f, r, g, b,  nx,  ny,        // 0: Başlangıç Üst
            fx1, fy1, 0.0f, r, g, b, -nx, -ny,    // 1: Başlangıç Alt
            fx2, fy2, 0.0f, r, g, b,  nx,  ny,  // 2: Bitiş Üst
            fx2, fy2, 0.0f, r, g, b, -nx, -ny  // 3: Bitiş Alt
    };

    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    stampGPU();
    glBindVertexArray(VAO);
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_DYNAMIC_DRAW);

    int stride = 8 * sizeof(float);
    // Position (0) -> aPos
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void*)0);
    glEnableVertexAttribArray(0);
    // Position (1) -> aColor
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    // Position (2) -> aNormal
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride, (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glBindVertexArray(0);
}

// GPU kaynaklarını temizle
void Basic_Line::clearGPU() {
    releaseGPU();
}

// Ekran döndürme gibi durumlarda GPU'dan silinen verileri tekrar hazırlayıp göndermeliyiz
void Basic_Line::setupGPU() {
    this->initGPU();
}

// Body'yi çiz
void Basic_Line::draw(GLuint shaderID) {
    glUniform1i(glGetUniformLocation(shaderID, "uIsSelected"), isSelected);
    glUniform1i(glGetUniformLocation(shaderID, "uIsConstrained"), parent && parent->isFullyConstrained);
    glUniform1i(glGetUniformLocation(shaderID, "uIsConstruction"), parent && parent->isConstruction);
    glBindVertexArray(this->VAO);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    glBindVertexArray(0);
}

void Basic_Line::updateGeometry(double _x1, double _y1, double _x2, double _y2) {
    this->x1 = _x1; this->y1 = _y1;
    this->x2 = _x2; this->y2 = _y2;

    double dx = x2 - x1;
    double dy = y2 - y1;
    double len = sqrt(dx * dx + dy * dy);
    float nx = (float)(-dy / len);
    float ny = (float)(dx / len);

    const float fx1 = (float)x1, fy1 = (float)y1, fx2 = (float)x2, fy2 = (float)y2;

    float vertices[] = {
            // x,  y,  z,   r, g, b,   nx,   ny
            fx1, fy1, 0.0f, r, g, b,  nx,  ny,        // 0: Başlangıç Üst
            fx1, fy1, 0.0f, r, g, b, -nx, -ny,    // 1: Başlangıç Alt
            fx2, fy2, 0.0f, r, g, b,  nx,  ny,  // 2: Bitiş Üst
            fx2, fy2, 0.0f, r, g, b, -nx, -ny  // 3: Bitiş Alt
    };

    if (VBO != 0) {
        glBindVertexArray(VAO);
        glBindBuffer(GL_ARRAY_BUFFER, VBO);

        // glBufferSubData: Mevcut belleği silmez, sadece üstüne yazar
        glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(vertices), vertices);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glBindVertexArray(0); // Temizle
    }
}

SelectionResult Basic_Line::hitTest(float worldX, float worldY, float tolerance){
    SelectionResult result;
    // Formül: P noktasının AB doğrusuna olan en yakın mesafesi
    double l2 = std::pow(x1 - x2, 2) + std::pow(y1 - y2, 2);
    if (l2 == 0.0) return result; // Çizgi aslında bir nokta

    // t izdüşüm katsayısı
    double t = ((worldX - x1) * (x2 - x1) + (worldY - y1) * (y2 - y1)) / l2;
    t = std::max(0.0, std::min(1.0, t)); // İzdüşüm çizgi sınırları içinde mi?

    double projectionX = x1 + t * (x2 - x1);
    double projectionY = y1 + t * (y2 - y1);

    double distBody = std::sqrt(std::pow(worldX - projectionX, 2) + std::pow(worldY - projectionY, 2));

    if (distBody <= tolerance) {
        result.bShape = this;
        result.part = ShapeType::BODY_LINE;
        return result;
    }
    return result;
}



// Constructor
Line::Line(double x1, double y1, double x2, double y2, float thickness, float r, float g, float b){
    this->x1 = x1;
    this->y1 = y1;
    this->x2 = x2;
    this->y2 = y2;
    this->r = r;
    this->g = g;
    this->b = b;
    this->thickness = thickness;

    this->body = new Basic_Line(this->x1, this->y1, this->x2, this->y2, this->thickness, this->r, this->g, this->b);
    this->body->shape_type = ShapeType::BODY_LINE;
    this->body->parent = this;

    this->startPoint = new Basic_Point(this->x1,this->y1,this->r,this->g,this->b,this->thickness);
    this->startPoint->shape_type = ShapeType::START_POINT;
    this->startPoint->parent = this;

    this->endPoint = new Basic_Point(this->x2,this->y2,this->r,this->g,this->b,this->thickness);
    this->endPoint->shape_type = ShapeType::END_POINT;
    this->endPoint->parent = this;
}

Line::~Line(){
    delete startPoint;
    delete endPoint;
    delete body;
}

// Ekran döndürme gibi durumlarda GPU'dan silinen verileri tekrar hazırlayıp göndermeliyiz
void Line::setupGPU() {
    this->body->setupGPU();
    this->startPoint->setupGPU();
    this->endPoint->setupGPU();
}

void Line::clearGPU() {
    this->body->clearGPU();
    this->startPoint->clearGPU();
    this->endPoint->clearGPU();
}

// Body ile birlikte başlangıç ve bitiş noktalarını da çizer
void Line::draw(GLuint shaderID) {
    this->body->draw(shaderID);
    this->startPoint->draw(shaderID);
    this->endPoint->draw(shaderID);
}

void Line::updateGrip(ShapeType part, double newX, double newY) {
    if (part == ShapeType::START_POINT) {
        this->x1 = newX;
        this->y1 = newY;
        this->startPoint->updatePosition(newX, newY);
    }
    else if (part == ShapeType::END_POINT) {
        this->x2 = newX;
        this->y2 = newY;
        this->endPoint->updatePosition(newX, newY);
    }

    // Gövde (Line Body) her iki durumda da değişmek zorundadır
    // Gövdeyi yeni x1, y1, x2, y2 değerleriyle baştan yaratmak yerine
    // Basic_Line içinde bir update metodu çağırıyoruz:
    this->body->updateGeometry(this->x1, this->y1, this->x2, this->y2);
}

SelectionResult Line::hitTest(float worldX, float worldY, float tolerance) {
    // Gizli yardımcı geometri seçilemez: görünmeyen bir şeyi tutup sürüklemek
    // ya da silmek kullanıcı için sebepsiz bir sürpriz olurdu (bkz.
    // Shape::showConstruction). Tek choke point: her mod bu yoldan geçiyor.
    if (!isVisible()) return SelectionResult{};
    SelectionResult result;

    // 1. Önce Başlangıç Noktası (Öncelikli)
    SelectionResult startRes = this->startPoint->hitTest(worldX, worldY, tolerance);
    if (startRes.part != ShapeType::NONE) {
        result.bShape = this->startPoint;
        result.part = ShapeType::START_POINT;
        return result;
    }

    // 2. Sonra Bitiş Noktası
    SelectionResult endRes = this->endPoint->hitTest(worldX, worldY, tolerance);
    if (endRes.part != ShapeType::NONE) {
        result.bShape = this->endPoint;
        result.part = ShapeType::END_POINT;
        return result;
    }

    // 3. En son Gövde (Body)
    result = this->body->hitTest(worldX, worldY, tolerance);
    if (result.part != ShapeType::NONE) {
        result.bShape = this->body;
        result.part = ShapeType::BODY_LINE;
        return result;
    }

    return result; // Hiçbiri tutmadıysa NONE döner
}

void Line::updateFromGrip(ShapeType part, double newX, double newY, double offX, double offY){
    if (part == ShapeType::BODY_LINE) {
        // 1. Mevcut boyutu/uzunluğu korumak için farkı hesapla
        double dx = x2 - x1;
        double dy = y2 - y1;

        // 2. İlk noktayı parmağa + ofsete göre yerleştir
        this->x1 = newX + offX;
        this->y1 = newY + offY;

        // 3. İkinci noktayı, aradaki mesafeyi koruyarak yerleştir
        this->x2 = x1 + dx;
        this->y2 = y1 + dy;

        // 4. Alt parçaları ve GPU'yu güncelle
        this->startPoint->updatePosition(x1, y1);
        this->endPoint->updatePosition(x2, y2);
        this->body->updateGeometry(x1, y1, x2, y2);
    }
    else if (part == ShapeType::START_POINT) {
        this->x1 = newX;
        this->y1 = newY;
        this->startPoint->updatePosition(newX, newY); // Senin az önce eklediğin metod
    }
    else if (part == ShapeType::END_POINT) {
        this->x2 = newX;
        this->y2 = newY;
        this->endPoint->updatePosition(newX, newY);
    }

    this->body->updateGeometry(x1, y1, x2, y2);
}

json Line::toJson() const {
    json j;
    j["type"] = "Line";
    j["x1"] = x1;
    j["y1"] = y1;
    j["x2"] = x2;
    j["y2"] = y2;
    j["thickness"] = thickness;
    j["r"] = r;
    j["g"] = g;
    j["b"] = b;
    j["isChamferEdge"] = isChamferEdge;
    j["isConstruction"] = isConstruction;
    return j;
}

Line* Line::fromJson(const json& j) {
    Line* l = new Line(j["x1"].get<double>(), j["y1"].get<double>(), j["x2"].get<double>(), j["y2"].get<double>(), j["thickness"], j["r"], j["g"], j["b"]);
    l->isChamferEdge = j.value("isChamferEdge", false);
    return l;
}

IntersectionData Line::getIntersectionData() const {
    IntersectionData d;
    d.category = CAT_LINE;
    d.line = { x1, y1, x2, y2 };
    return d;
}

void Line::getSubShapes(std::vector<BasicShape*>& outPoints, std::vector<BasicShape*>& outBodies) const {
    outBodies.push_back(body);
    outPoints.push_back(startPoint);
    outPoints.push_back(endPoint);
}