//
// Created by sumercan on 24.01.2026.
//

#include "Utils.h"
#include <vector>

void Utils::checkGlError(const char *op) {
    for (GLint error = glGetError(); error; error = glGetError()) {
        LOGE("after %s() glError (0x%x)\n", op, error);
    }
}

GLuint Utils::checkCompileErrors(GLuint shader, const std::string &type) {
    GLint success;
    GLchar infoLog[1024];
    if (type != "PROGRAM") {
        glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
        if (!success) {
            glGetShaderInfoLog(shader, 1024, nullptr, infoLog);
            LOGE("Shader Derleme Hatası (%s): %s", type.c_str(), infoLog);
        }
    } else {
        glGetProgramiv(shader, GL_LINK_STATUS, &success);
        if (!success) {
            glGetProgramInfoLog(shader, 1024, nullptr, infoLog);
            LOGE("Program Bağlama Hatası: %s", infoLog);
        }
    }
    return success;
}

GLuint Utils::loadShaderProgram(const char *vertexSource, const char *fragmentSource) {
    GLuint vertex_shader = glCreateShader(GL_VERTEX_SHADER);
    glShaderSource(vertex_shader, 1, &vertexSource, nullptr);
    glCompileShader(vertex_shader);
    checkCompileErrors(vertex_shader, "VERTEX");

    GLuint fragment_shader = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(fragment_shader, 1, &fragmentSource, nullptr);
    glCompileShader(fragment_shader);
    checkCompileErrors(fragment_shader, "FRAGMENT");

    GLuint shaderProgram = glCreateProgram();
    glAttachShader(shaderProgram, vertex_shader);
    glAttachShader(shaderProgram, fragment_shader);
    glLinkProgram(shaderProgram);
    checkCompileErrors(shaderProgram, "PROGRAM");

    glDeleteShader(vertex_shader);
    glDeleteShader(fragment_shader);

    return shaderProgram;
}

std::string Utils::readShaderFromAssets(AAssetManager* assetManager, const char* filename) {
    // Güvenlik Kontrolü: Manager veya Dosya ismi NULL mı?
    if (assetManager == nullptr) {
        LOGE("Hata: AssetManager NULL! JNI'dan gelmemis olabilir.");
        return "";
    }
    if (filename == nullptr) {
        LOGE("Hata: Filename NULL!");
        return "";
    }

    AAsset* asset = AAssetManager_open(assetManager, filename, AASSET_MODE_BUFFER);

    // Güvenlik Kontrolü: Dosya gercekten acildi mi?
    if (!asset) {
        LOGE("Hata: Dosya acilamadi! Yol: %s", filename);
        return "";
    }

    off_t length = AAsset_getLength(asset);
    std::vector<char> buffer(length + 1);
    AAsset_read(asset, buffer.data(), length);
    buffer[length] = '\0'; // String sonu karakteri

    AAsset_close(asset);
    return std::string(buffer.data());
}