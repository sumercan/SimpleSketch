#include <GLES3/gl3.h>

// No-op GL implementasyonları — sadece link edilebilsin diye. VAO/VBO gibi
// "handle" isteyen fonksiyonlar basit sayaçlarla sahte ama benzersiz ID döner
// (kod bunları asla gerçek anlamda kullanmıyor, sadece 0'dan farklı olmaları
// yeterli — clearGPU/hitTest gibi yerlerde "VAO>0" kontrolleri var).
static GLuint g_nextId = 1;

void glGenVertexArrays(GLsizei n, GLuint* arrays) { for (GLsizei i = 0; i < n; ++i) arrays[i] = g_nextId++; }
void glGenBuffers(GLsizei n, GLuint* buffers) { for (GLsizei i = 0; i < n; ++i) buffers[i] = g_nextId++; }
void glBindVertexArray(GLuint) {}
void glBindBuffer(GLenum, GLuint) {}
void glBufferData(GLenum, GLsizeiptr, const void*, GLenum) {}
void glBufferSubData(GLenum, GLintptr, GLsizeiptr, const void*) {}
void glVertexAttribPointer(GLuint, GLint, GLenum, GLboolean, GLsizei, const void*) {}
void glEnableVertexAttribArray(GLuint) {}
void glDeleteVertexArrays(GLsizei, const GLuint*) {}
void glDeleteBuffers(GLsizei, const GLuint*) {}
void glDrawArrays(GLenum, GLint, GLsizei) {}
GLint glGetUniformLocation(GLuint, const GLchar*) { return -1; }
void glUniform1i(GLint, GLint) {}
void glUniform1f(GLint, GLfloat) {}
void glUniform2f(GLint, GLfloat, GLfloat) {}
void glUniformMatrix4fv(GLint, GLsizei, GLboolean, const GLfloat*) {}
void glUseProgram(GLuint) {}
void glClear(GLuint) {}
void glClearColor(GLfloat, GLfloat, GLfloat, GLfloat) {}
void glEnable(GLenum) {}
void glBlendFunc(GLenum, GLenum) {}
void glViewport(GLint, GLint, GLsizei, GLsizei) {}

// GLES_Renderer'ın shader yükleme yardımcıları (test düzeneğinde shader yok; onSurfaceCreated çağrılmaz).
#include "utils/Utils.h"
GLuint Utils::loadShaderProgram(const char*, const char*) { return 0; }
std::string Utils::readShaderFromAssets(AAssetManager*, const char*) { return std::string(); }
