#ifndef SIMPLE_SKETCH_HISTORYMANAGER_H
#define SIMPLE_SKETCH_HISTORYMANAGER_H

#include <deque>
#include <string>

class ShapeBox;

// Undo/Redo yığınları. ShapeBox bu yapıyı üye olarak taşır, mantık HistoryManager'da durur.
struct HistoryState {
    std::deque<std::string> undoStack;
    std::deque<std::string> redoStack;
    // > 0 iken pushState yazmaz: çok adımlı bir araç (ör. Döndür'ün omurgaları) ara
    // durumları geçmişe bırakmasın, Geri Al işlemi TEK adımda kaldırsın (bkz. HistoryBatch).
    int suspendDepth = 0;
    // Askıdayken yutulan pushState sayısı — toplayıcı (ör. DrawingManager) işlem sonunda TEK pushState gerekip
    // gerekmediğini buradan anlar.
    int suppressedPushes = 0;
};

// Kapsam boyunca pushState'i askıya alır; işlem sonunda çağıran TEK pushState yapar.
// 2026-11-10: Döndür orijin etrafında her omurga için addCoincidentToAxis → pushState
// çağırıyordu; 3'lü kanal dizisi geçmişe 7 ara durum yazıyor, Geri Al yarı bağlı
// kopyalara dönüyordu.
struct HistoryBatch {
    HistoryState& h;
    explicit HistoryBatch(HistoryState& state) : h(state) { ++h.suspendDepth; }
    ~HistoryBatch() { --h.suspendDepth; }
    HistoryBatch(const HistoryBatch&) = delete;
    HistoryBatch& operator=(const HistoryBatch&) = delete;
};

class HistoryManager {
public:
    static constexpr size_t MAX_HISTORY = 50;

    static void pushState(ShapeBox* box);
    static void undo(ShapeBox* box);
    static void redo(ShapeBox* box);

    // load() sonrası: geçmişi sıfırlar ve yüklenen state'i base yapar
    static void reset(ShapeBox* box);
};

#endif // SIMPLE_SKETCH_HISTORYMANAGER_H
