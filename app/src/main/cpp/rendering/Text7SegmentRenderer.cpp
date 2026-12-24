#include "Text7SegmentRenderer.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

static const bool kDigitSegments[10][7] = {
    {1,1,1,1,1,1,0}, // 0
    {0,1,1,0,0,0,0}, // 1
    {1,1,0,1,1,0,1}, // 2
    {1,1,1,1,0,0,1}, // 3
    {0,1,1,0,0,1,1}, // 4
    {1,0,1,1,0,1,1}, // 5
    {1,0,1,1,1,1,1}, // 6
    {1,1,1,0,0,0,0}, // 7
    {1,1,1,1,1,1,1}, // 8
    {1,1,1,1,0,1,1}, // 9
};

void Text7SegmentRenderer::drawTempLines(const float* verts, int vertCount, int floatsPerVertex) {
    if (vertCount <= 0) return;
    const float hw = 0.5f * strokeWidth();
    std::vector<float> quads;
    quads.reserve((size_t)(vertCount / 2) * 6 * floatsPerVertex);
    for (int i = 0; i + 1 < vertCount; i += 2) {
        const float* a = verts + i * floatsPerVertex;
        const float* b = a + floatsPerVertex;
        float dx = b[0] - a[0], dy = b[1] - a[1];
        const float len = std::sqrt(dx * dx + dy * dy);
        if (len > 0.0f) { dx *= hw / len; dy *= hw / len; } else { dx = hw; dy = 0.0f; }
        // Uçlar yarım kalınlık uzar: rakam segmentleri köşede boşluksuz birleşir.
        auto corner = [&](const float* p, float along, float side) {
            const size_t at = quads.size();
            quads.insert(quads.end(), p, p + floatsPerVertex);
            quads[at]     += along * dx - side * dy;
            quads[at + 1] += along * dy + side * dx;
        };
        corner(a, -1, -1); corner(b, 1, -1); corner(b, 1, 1);
        corner(a, -1, -1); corner(b, 1, 1);  corner(a, -1, 1);
    }
    const int quadVerts = (int)(quads.size() / floatsPerVertex);

    GLuint tmpVAO = 0, tmpVBO = 0;
    glGenVertexArrays(1, &tmpVAO);
    glGenBuffers(1, &tmpVBO);
    glBindVertexArray(tmpVAO);
    glBindBuffer(GL_ARRAY_BUFFER, tmpVBO);
    glBufferData(GL_ARRAY_BUFFER, quads.size() * sizeof(float), quads.data(), GL_STREAM_DRAW);

    int stride = floatsPerVertex * sizeof(float);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride, (void*)(6 * sizeof(float)));
    glEnableVertexAttribArray(2);

    glDrawArrays(GL_TRIANGLES, 0, quadVerts);

    glBindVertexArray(0);
    glDeleteVertexArrays(1, &tmpVAO);
    glDeleteBuffers(1, &tmpVBO);
}

void Text7SegmentRenderer::drawDigit(char c, float originX, float originY, float w, float h,
                                     float r, float g, float b) {
    if (c == '.') {
        float d = w * 0.18f;
        float verts[16] = {
            originX, originY, 0.f, r,g,b, 0.f,0.f,
            originX + d, originY, 0.f, r,g,b, 0.f,0.f,
        };
        drawTempLines(verts, 2, 8);
        return;
    }
    // 'x' (çarpı) ve '*' (DERECE işareti) — pah etiketi "a x 45°" için eklendi
    // (2026-09-01). 7-segment tablosu yalnızca rakamları biliyor; bu ikisi doğrudan
    // çizgi olarak çiziliyor. Derece için küçük bir KARE halka kullanılıyor: bu ölçekte
    // (charH ~5 dünya birimi) bir daireden ayırt edilemiyor ve 4 segment yetiyor.
    if (c == 'x') {
        const float y0 = h * 0.15f, y1 = h * 0.65f;
        float verts[32];
        int vi = 0;
        auto seg = [&](float ax, float ay, float bx, float by) {
            int base = vi * 8;
            verts[base+0]=originX+ax; verts[base+1]=originY+ay; verts[base+2]=0.f;
            verts[base+3]=r; verts[base+4]=g; verts[base+5]=b; verts[base+6]=0.f; verts[base+7]=0.f;
            base += 8;
            verts[base+0]=originX+bx; verts[base+1]=originY+by; verts[base+2]=0.f;
            verts[base+3]=r; verts[base+4]=g; verts[base+5]=b; verts[base+6]=0.f; verts[base+7]=0.f;
            vi += 2;
        };
        seg(0, y0, w, y1);
        seg(0, y1, w, y0);
        drawTempLines(verts, vi, 8);
        return;
    }
    if (c == '*') {
        const float d = w * 0.55f, y0 = h * 0.62f;
        float verts[64];
        int vi = 0;
        auto seg = [&](float ax, float ay, float bx, float by) {
            int base = vi * 8;
            verts[base+0]=originX+ax; verts[base+1]=originY+ay; verts[base+2]=0.f;
            verts[base+3]=r; verts[base+4]=g; verts[base+5]=b; verts[base+6]=0.f; verts[base+7]=0.f;
            base += 8;
            verts[base+0]=originX+bx; verts[base+1]=originY+by; verts[base+2]=0.f;
            verts[base+3]=r; verts[base+4]=g; verts[base+5]=b; verts[base+6]=0.f; verts[base+7]=0.f;
            vi += 2;
        };
        seg(0, y0,     d, y0);
        seg(d, y0,     d, y0 + d);
        seg(d, y0 + d, 0, y0 + d);
        seg(0, y0 + d, 0, y0);
        drawTempLines(verts, vi, 8);
        return;
    }
    if (c < '0' || c > '9') return;
    const bool* seg = kDigitSegments[c - '0'];
    float hw = h * 0.5f;
    float verts[14 * 8];
    int vi = 0;
    auto addSeg = [&](float x1, float y1, float x2, float y2) {
        int base = vi * 8;
        verts[base+0]=originX+x1; verts[base+1]=originY+y1; verts[base+2]=0.f;
        verts[base+3]=r; verts[base+4]=g; verts[base+5]=b; verts[base+6]=0.f; verts[base+7]=0.f;
        base += 8;
        verts[base+0]=originX+x2; verts[base+1]=originY+y2; verts[base+2]=0.f;
        verts[base+3]=r; verts[base+4]=g; verts[base+5]=b; verts[base+6]=0.f; verts[base+7]=0.f;
        vi += 2;
    };
    if (seg[0]) addSeg(0, h,  w, h);
    if (seg[1]) addSeg(w, hw, w, h);
    if (seg[2]) addSeg(w, 0,  w, hw);
    if (seg[3]) addSeg(0, 0,  w, 0);
    if (seg[4]) addSeg(0, 0,  0, hw);
    if (seg[5]) addSeg(0, hw, 0, h);
    if (seg[6]) addSeg(0, hw, w, hw);
    if (vi > 0) drawTempLines(verts, vi, 8);
}

// Bir karakterin ilerletme genişliği. '.' dar, '*' (derece) dar, ötekiler tam.
static float advanceFor(char c, float charW) {
    if (c == '.') return charW * 0.5f;
    if (c == '*') return charW * 0.9f;
    return charW * 1.3f;
}

void Text7SegmentRenderer::drawString(const char* text, float centerX, float centerY,
                                      float charW, float charH, float r, float g, float b) {
    if (!text) return;
    size_t len = strlen(text);
    float totalW = 0.0f;
    for (size_t i = 0; i < len; ++i) totalW += advanceFor(text[i], charW);

    float x = centerX - totalW * 0.5f;
    float y = centerY - charH * 0.5f;
    for (size_t i = 0; i < len; ++i) {
        drawDigit(text[i], x, y, charW, charH, r, g, b);
        x += advanceFor(text[i], charW);
    }
}

void Text7SegmentRenderer::formatNumber(char* buf, unsigned bufSize, float value, int maxDecimals) {
    if (!buf || bufSize == 0) return;
    if (maxDecimals < 0) maxDecimals = 0;
    snprintf(buf, bufSize, "%.*f", maxDecimals, value);
    if (maxDecimals == 0) return;
    // Sondaki sıfırları (ve kalan yalnız noktayı) at: "26.80" → "26.8", "60.00" → "60".
    char* dot = strchr(buf, '.');
    if (!dot) return;
    char* end = buf + strlen(buf) - 1;
    while (end > dot && *end == '0') *end-- = '\0';
    if (end == dot) *end = '\0';
    // "-0" gibi bir kalıntı okunmaz bir etikettir; sadeleştir.
    if (buf[0] == '-' && buf[1] == '0' && buf[2] == '\0') { buf[0] = '0'; buf[1] = '\0'; }
}

void Text7SegmentRenderer::drawNumber(float value, float centerX, float centerY, float charW, float charH,
                                      float r, float g, float b, int maxDecimals) {
    char buf[32];
    formatNumber(buf, sizeof(buf), value, maxDecimals);
    drawString(buf, centerX, centerY, charW, charH, r, g, b);
}

float Text7SegmentRenderer::textWidth(const char* text, float charW) {
    if (!text) return 0.0f;
    float w = 0.0f;
    for (const char* c = text; *c; ++c) w += advanceFor(*c, charW);
    return w;
}
