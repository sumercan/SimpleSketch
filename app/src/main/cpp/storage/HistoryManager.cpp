#include "HistoryManager.h"
#include "JsonSerializer.h"
#include "ShapeRepository.h"
#include "../ShapeBox.h"

void HistoryManager::pushState(ShapeBox* box) {
    if (box->history.suspendDepth > 0) { ++box->history.suppressedPushes; return; }
    std::string currentState = JsonSerializer::save(box);
    auto& undoStack = box->history.undoStack;
    if (!undoStack.empty() && undoStack.back() == currentState) return;
    undoStack.push_back(currentState);
    if (undoStack.size() > MAX_HISTORY) undoStack.pop_front();
    box->history.redoStack.clear();
}

void HistoryManager::undo(ShapeBox* box) {
    auto& undoStack = box->history.undoStack;
    if (undoStack.size() <= 1) return;
    std::string currentState = undoStack.back();
    undoStack.pop_back();
    box->history.redoStack.push_back(currentState);
    JsonSerializer::loadShapes(box, undoStack.back());
    ShapeRepository::reloadGPU(box);
}

void HistoryManager::redo(ShapeBox* box) {
    auto& redoStack = box->history.redoStack;
    if (redoStack.empty()) return;
    std::string nextState = redoStack.back();
    redoStack.pop_back();
    box->history.undoStack.push_back(nextState);
    JsonSerializer::loadShapes(box, nextState);
    ShapeRepository::reloadGPU(box);
}

void HistoryManager::reset(ShapeBox* box) {
    box->history.undoStack.clear();
    box->history.redoStack.clear();
    pushState(box);
}
