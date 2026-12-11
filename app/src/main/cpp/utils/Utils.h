//
// Created by sumercan on 24.01.2026.
//

#ifndef SIMPLE_SKETCH_UTILS_H
#define SIMPLE_SKETCH_UTILS_H

#include <android/log.h>
#include <GLES3/gl3.h>
#include <android/asset_manager.h>
#include <android/asset_manager_jni.h>
#include <string>

#define LOG_TAG "GLES_DEBUG"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)
#define LOGD(...) __android_log_print(ANDROID_LOG_DEBUG, LOG_TAG, __VA_ARGS__)

class Utils{
public:
    // OpenGL hatalarını yakalayan yardımcı fonksiyon
    static void checkGlError(const char *op);

    // OpenGL derleme hatalarını kontrol eden fonksiyon
    static GLuint checkCompileErrors(GLuint shader, const std::string &type);

    // Shader kaynakları alıp derleyen ve program oluşturan fonksiyon
    static GLuint loadShaderProgram(const char *vertexSource, const char *fragmentSource);

    static std::string readShaderFromAssets(AAssetManager* assetManager, const char* filename);

private:
};


#endif //SIMPLE_SKETCH_UTILS_H
