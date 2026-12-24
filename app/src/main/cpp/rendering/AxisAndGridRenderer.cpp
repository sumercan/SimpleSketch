#include "AxisAndGridRenderer.h"
#include "../snap/SnapManager.h"
#include "../utils/CanvasTheme.h"
#include <algorithm>
#include <cmath>
#include <vector>

void AxisAndGridRenderer::setup(GLuint& axisVAO, GLuint& axisVBO,
                                GLuint& originVAO, GLuint& originVBO) {
    // Eski kaynakları temizle (context yeniden oluşturulduğunda)
    if (axisVAO)   { glDeleteVertexArrays(1, &axisVAO);   axisVAO  = 0; }
    if (axisVBO)   { glDeleteBuffers(1, &axisVBO);         axisVBO  = 0; }
    if (originVAO) { glDeleteVertexArrays(1, &originVAO); originVAO = 0; }
    if (originVBO) { glDeleteBuffers(1, &originVBO);       originVBO = 0; }

    // Eksen uzunluğu (dünya birimi). Eskiden 1000'di: y=2500'deki bir parçada eksenler
    // hiç görünmüyordu. En uzak zoom'da (MIN_ZOOM=0.01) ekranın uzun kenarına ~45 000
    // birim sığar; 1e5 her zaman ekran dışına taşar. Eksenler tam eksen hizalı olduğundan
    // büyük koordinatın float hatası yalnızca uç noktayı (ekran dışı) etkiler.
    const float E = 100000.0f;
    // Format: x, y, z,  r, g, b,  nx, ny — her eksen bir şerit (GL_TRIANGLE_STRIP), kalınlığı draw() verir.
    float axisVerts[] = {
        -E, 0.0f, 0.0f,  1.0f, 0.0f, 0.0f,  0.0f, -1.0f,  // X ekseni (kırmızı)
        -E, 0.0f, 0.0f,  1.0f, 0.0f, 0.0f,  0.0f,  1.0f,
         E, 0.0f, 0.0f,  1.0f, 0.0f, 0.0f,  0.0f, -1.0f,
         E, 0.0f, 0.0f,  1.0f, 0.0f, 0.0f,  0.0f,  1.0f,
        0.0f, -E, 0.0f,  0.0f, 1.0f, 0.0f, -1.0f,  0.0f,  // Y ekseni (yeşil)
        0.0f, -E, 0.0f,  0.0f, 1.0f, 0.0f,  1.0f,  0.0f,
        0.0f,  E, 0.0f,  0.0f, 1.0f, 0.0f, -1.0f,  0.0f,
        0.0f,  E, 0.0f,  0.0f, 1.0f, 0.0f,  1.0f,  0.0f,
    };
    glGenVertexArrays(1, &axisVAO);
    glGenBuffers(1, &axisVBO);
    glBindVertexArray(axisVAO);
    glBindBuffer(GL_ARRAY_BUFFER, axisVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(axisVerts), axisVerts, GL_STATIC_DRAW);
    int stride = 8 * sizeof(float);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride, (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glBindVertexArray(0);

    // Orijin noktası (beyaz)
    float originVert[] = { 0.0f, 0.0f, 0.0f,  1.0f, 1.0f, 1.0f,  0.0f, 0.0f };
    glGenVertexArrays(1, &originVAO);
    glGenBuffers(1, &originVBO);
    glBindVertexArray(originVAO);
    glBindBuffer(GL_ARRAY_BUFFER, originVBO);
    glBufferData(GL_ARRAY_BUFFER, sizeof(originVert), originVert, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride, (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);
    glBindVertexArray(0);
}

void AxisAndGridRenderer::draw(GLuint shaderProgram, GLuint axisVAO, GLuint originVAO,
                               bool axisXSelected, bool axisYSelected, bool originSelected,
                               float unitsToPixels, float shapeThickness) {
    // TAM SAYI piksel, en az 2 (2026-12-18, telefondaki bildirim): 1440 piksellik panel 1080 ayarında çalışırken sistem
    // görüntüyü büyütüyor; 1 piksellik çizgi konumuna göre iki piksele bölünüp kaydırdıkça soluyordu.
    const float px = std::max(2.0f, std::round(0.37f * unitsToPixels));
    const GLint uThickness = glGetUniformLocation(shaderProgram, "uThickness");
    glUniform1f(uThickness, unitsToPixels > 0.0f ? px / unitsToPixels : shapeThickness);
    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsConstrained"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsConstruction"), 0);
    // Orijin noktası DOLU çizilsin: uniform program nesnesinde kalıcı olduğu için
    // bir önceki karenin son türetilmiş noktasından "halka" sızabilir.
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsDerivedPoint"), 0);
    const GLint uMaxLum = glGetUniformLocation(shaderProgram, "uMaxLuminance");
    glUniform1f(uMaxLum, canvas_theme::maxLuminance(canvas_theme::kAxisContrast));
    glBindVertexArray(axisVAO);

    glUniform1i(glGetUniformLocation(shaderProgram, "uIsSelected"), axisXSelected ? 1 : 0);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4); // X ekseni

    glUniform1i(glGetUniformLocation(shaderProgram, "uIsSelected"), axisYSelected ? 1 : 0);
    glDrawArrays(GL_TRIANGLE_STRIP, 4, 4); // Y ekseni
    glUniform1f(uMaxLum, canvas_theme::maxLuminance(canvas_theme::kInkContrast));
    glUniform1f(uThickness, shapeThickness);     // orijin noktası ve şekiller kendi kalınlığında

    glBindVertexArray(0);

    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 1);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsSelected"), originSelected ? 1 : 0);
    glBindVertexArray(originVAO);
    glDrawArrays(GL_POINTS, 0, 1);
    glBindVertexArray(0);
}

void AxisAndGridRenderer::drawGrid(GLuint shaderProgram, float camX, float camY,
                                   float viewWidth, float viewHeight, float zoomLevel) {
    float spacing = SnapManager::computeGridSpacing(zoomLevel);
    if (spacing <= 0.0f) return;

    float halfW = (viewWidth  / 2.0f) / zoomLevel;
    float halfH = (viewHeight / 2.0f) / zoomLevel;
    float left = camX - halfW, right = camX + halfW;
    float bottom = camY - halfH, top = camY + halfH;

    // Güvenlik: aşırı zoom-out'ta bile makul sayıda çizgi (computeGridSpacing bunu
    // zaten önlüyor ama bir kenar durumu kaçarsa görünmez pahalı bir çizim yerine
    // sessizce atlanır).
    if ((right - left) / spacing > 1000.0f) return;

    const auto [cr, cg, cb] = canvas_theme::grid();
    std::vector<float> verts;

    float startX = std::floor(left / spacing) * spacing;
    for (float x = startX; x <= right; x += spacing) {
        verts.insert(verts.end(), {
            x, bottom, 0.f, cr, cg, cb, 0.f, 0.f,
            x, top,    0.f, cr, cg, cb, 0.f, 0.f,
        });
    }
    float startY = std::floor(bottom / spacing) * spacing;
    for (float y = startY; y <= top; y += spacing) {
        verts.insert(verts.end(), {
            left,  y, 0.f, cr, cg, cb, 0.f, 0.f,
            right, y, 0.f, cr, cg, cb, 0.f, 0.f,
        });
    }
    if (verts.empty()) return;

    GLuint tmpVAO, tmpVBO;
    glGenVertexArrays(1, &tmpVAO);
    glGenBuffers(1, &tmpVBO);
    glBindVertexArray(tmpVAO);
    glBindBuffer(GL_ARRAY_BUFFER, tmpVBO);
    glBufferData(GL_ARRAY_BUFFER, verts.size() * sizeof(float), verts.data(), GL_STREAM_DRAW);
    int stride = 8 * sizeof(float);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride, (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);

    glUniform1i(glGetUniformLocation(shaderProgram, "isPoint"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsSelected"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsConstrained"), 0);
    glUniform1i(glGetUniformLocation(shaderProgram, "uIsConstruction"), 0);
    // Izgaranın rengi zemine göre zaten seçildi; koyulaştırma uygulanmaz.
    const GLint uMaxLum = glGetUniformLocation(shaderProgram, "uMaxLuminance");
    glUniform1f(uMaxLum, 1.0f);
    glDrawArrays(GL_LINES, 0, (GLsizei)(verts.size() / 8));
    glUniform1f(uMaxLum, canvas_theme::maxLuminance(canvas_theme::kInkContrast));

    glBindVertexArray(0);
    glDeleteVertexArrays(1, &tmpVAO);
    glDeleteBuffers(1, &tmpVBO);
}
