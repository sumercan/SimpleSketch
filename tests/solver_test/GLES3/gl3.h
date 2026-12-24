// Masaüstü (Linux) test derlemesi için minimal GLES3 stub'ı. Gerçek GL context
// gerektirmeden ShapeBox.cpp + primitives'i derleyip solver mantığını test
// edebilmek için sadece kullanılan sembolleri tanımlar.
#ifndef STUB_GLES3_GL3_H
#define STUB_GLES3_GL3_H

typedef unsigned int GLuint;
typedef int GLint;
typedef unsigned int GLenum;
typedef unsigned char GLboolean;
typedef float GLfloat;
typedef int GLsizei;
typedef char GLchar;
typedef long GLsizeiptr;
typedef long GLintptr;
typedef void GLvoid;

#define GL_ARRAY_BUFFER 0x8892
#define GL_DYNAMIC_DRAW 0x88E8
#define GL_FALSE 0
#define GL_TRUE 1
#define GL_FLOAT 0x1406
#define GL_POINTS 0x0000
#define GL_TRIANGLE_STRIP 0x0005
#define GL_LINES 0x0001
#define GL_TRIANGLES 0x0004
#define GL_STREAM_DRAW 0x88E0
#define GL_STATIC_DRAW 0x88E4
#define GL_BLEND 0x0BE2
#define GL_COLOR_BUFFER_BIT 0x00004000
#define GL_SRC_ALPHA 0x0302
#define GL_ONE_MINUS_SRC_ALPHA 0x0303

#ifdef __cplusplus
extern "C" {
#endif

void glGenVertexArrays(GLsizei n, GLuint* arrays);
void glGenBuffers(GLsizei n, GLuint* buffers);
void glBindVertexArray(GLuint array);
void glBindBuffer(GLenum target, GLuint buffer);
void glBufferData(GLenum target, GLsizeiptr size, const void* data, GLenum usage);
void glBufferSubData(GLenum target, GLintptr offset, GLsizeiptr size, const void* data);
void glVertexAttribPointer(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride, const void* pointer);
void glEnableVertexAttribArray(GLuint index);
void glDeleteVertexArrays(GLsizei n, const GLuint* arrays);
void glDeleteBuffers(GLsizei n, const GLuint* buffers);
void glDrawArrays(GLenum mode, GLint first, GLsizei count);
GLint glGetUniformLocation(GLuint program, const GLchar* name);
void glUniform1i(GLint location, GLint v0);
// GLES_Renderer / AxisAndGridRenderer (2026-11-18: Çakışık aracı ve çizim jestleri test düzeneğinde)
void glUniform1f(GLint location, GLfloat v0);
void glUniform2f(GLint location, GLfloat v0, GLfloat v1);
void glUniformMatrix4fv(GLint location, GLsizei count, GLboolean transpose, const GLfloat* value);
void glUseProgram(GLuint program);
void glClear(GLuint mask);
void glClearColor(GLfloat r, GLfloat g, GLfloat b, GLfloat a);
void glEnable(GLenum cap);
void glBlendFunc(GLenum sfactor, GLenum dfactor);
void glViewport(GLint x, GLint y, GLsizei w, GLsizei h);

#ifdef __cplusplus
}
#endif

#endif
