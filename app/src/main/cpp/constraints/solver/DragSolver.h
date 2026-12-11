#ifndef SIMPLE_SKETCH_DRAGSOLVER_H
#define SIMPLE_SKETCH_DRAGSOLVER_H

// İKİ KATMANLI SÜRÜKLEME KARESİ (2026-11-15) — kullanıcı sürüklemesinin tek çözücüsü
// (ConstraintSolver::enforceConstraintsStrict çağırır).
//
//     SERT katman   : kısıt denklemleri F(x) = 0 — her kabul edilen karede TAM sağlanır
//     YUMUŞAK katman: ½·Σ wⱼ(xⱼ − tⱼ)² + ½·‖S(x)‖² — yalnız kalan serbestlik içinde küçültülür
//                     (t: kare başı / parmak hedefi; S: evalResiduals'ın yumuşak satırları)
// Her iterasyon eşitlik kısıtlı Gauss-Newton (SQP) adımı; seyrek yarı-tanımlı KKT (LDLᵀ), bileşik
// adım (sönümlü normal + teğet), güven bölgesi + çizgi araması + ikinci mertebe düzeltme
// (ayrıntı: DragSolver.cpp, solvePhase).
//
// İki faz:
//   1) sürüklenen grip / gövde PARMAKTA DONUK (bilinmeyen değil). Yakınsarsa parmak TAM izlenir.
//   2) yakınsamazsa grip serbest, parmak AĞIR yumuşak hedef: sonuç parmağın erişilebilir
//      kümeye izdüşümü. Parmaktan başlayan çözüm oturmazsa (ya da amacı kare başınınkinden kötüyse) aynı amaç
//      KARE BAŞINDAN (geçerli nokta) çözülür; o da oturmazsa görülen en iyi GEÇERLİ iterasyon — en kötü ihtimalle
//      kare başı — kabul edilir. Çelişki yalnız kare başı bile sert kısıtları sağlamıyorsa (Aşama B, 2026-11-16).
// Ön-çözüm yamaları (snapDraggedGripToPointOnShape …), tam kısıtlı şekil kapısı, kare başı
// anlık görüntüsü ve ret yolunda geri yükleme ÇAĞIRANDA (enforceConstraintsStrict) kalır.
// Kaynak: tests/solver_test/proto_two_layer.h (2026-11-14 prototipi) — bu dosya ona bağımlı değil.

#include "ConstraintSolver.h"
#include <set>

class ShapeBox;

class DragSolver {
public:
    enum class Result {
        Accepted,   // sistem commit edildi (oturan faz, kare başından çözüm ya da en iyi GEÇERLİ iterasyon — en kötü
                    // ihtimalle kare başında kalış; uyarı yok)
        Rejected,   // geçerli nokta bulunamadı ve kare başı durumu bilinmiyor (çağıran anlık görüntü vermedi) — sessiz
        Conflict    // geçerli nokta bulunamadı ve kare başı durumu bile sert kısıtları sağlamıyor (gerçek çelişki — çağıran uyarır)
                    // (Aşama B, 2026-11-16: karar artık 1. fazın parmak uzaklığından gelen ölçeksiz artığına bakmıyor.)
    };

    // Kare istatistiği (yalnız ölçüm için; davranışı etkilemez).
    struct Stats {
        long frames = 0, phase2 = 0, rejected = 0, conflicts = 0;
        long iters = 0, maxItersFrame = 0;
        double worstHardResidual = 0.0;   // kabul edilen karelerde en büyük |sert satır| (ölçeksiz)
        long framesAbove1e7 = 0;          // kabul edilen ve en büyük |sert satır| > 1e-7 olan kare
        long staticPivots = 0, socAccepted = 0, maxIterHits = 0, singularFrames = 0, foldKicks = 0, foldKickRescues = 0;
        // ── Aşama B ölçümü (2026-11-16): yalnız SS_DRAGSTATS tanımlıyken (test Makefile'ı) doldurulur; uygulama
        // derlemesinde bu alanlar hep sıfırdır, hiçbir kod yolu onları okumaz. Davranışı ETKİLEMEZ.
        // enforceConstraintsStrict: kapıdan geçen çağrı, tam kısıtlı kapısı, ret (geri yükleme), uyarı.
        long strictCalls = 0, strictGate = 0, strictRestored = 0, strictConflictWarn = 0;
        double strictMsSum = 0.0, strictMsMax = 0.0;      // kapıdan geçen çağrının süresi
        // solveFrame kare sonuçları
        long phase1Ok = 0, phase2Ok = 0, phase2Fail = 0;
        // 2. faz geri dönüşleri (Aşama B adım 1): parmaktan çözüm oturdu ama amacı kare başınınkinden kötü; kare
        // başından çözüm oturdu; en iyi geçerli iterasyon kabul edildi; o iterasyon kare başının kendisi (yerinde kal).
        long phase2WorseThanStart = 0, phase2StartOk = 0, phase2BestFeasible = 0, phase2StayAtStart = 0;
        long anchorFramesSingular = 0, anchorFramesUnconverged = 0, kickFrames = 0, kickRescueFrames = 0;
        long singularFramesAll = 0;                       // tekil sayılan kare (anchor olsun olmasın)
        int  depMax = 0, baselineMax = 0;                 // kare başı bağımlı sert satır / öğrenilmiş taban (en büyük)
        double frameMsSum = 0.0, frameMsMax = 0.0;
        // solvePhase çağrıları (çapadan / kurtarma çözümleri dahil)
        long phaseSolves = 0, phaseItersSum = 0, phaseItersMax = 0;
        // oturmayan solvePhase'in nedeni
        long failEval = 0, failInfeasible = 0, failNoProgress = 0, failIterCap = 0, failNaN = 0;
        // 1. faz erişim dışı kısayolu (Aşama B adım 2): ek denemeler atlandı. Taban yoklaması (adım 3): yapılan / tabanı indiren.
        long p1OutOfReachSkips = 0, rankProbes = 0, rankProbeLowered = 0;
        // Kazara birleşme bekçisi (2026-11-17): açık görüntüden yeniden çözüm denemesi / alınan.
        long coalesceTries = 0, coalesceRescues = 0;
    };
    static Stats& stats();
    static void resetStats();
    static bool trace;   // yalnız ölçüm programları: iterasyon izini stderr'e yazar
    // SÜREKLİLİK BEKÇİSİ (2026-11-23; 78. teknik resim). 2. fazda kare başından, parmağın o karedeki adımının kJumpRatio katından
    // fazla uzaklaşan sonuç ÖBÜR DALA atlamadır (kol ucu ölü noktadayken ulaşılamayan hedefe çekişte makara bir karede 24 birim). Böyle
    // bir sonuç yerine kare başından (süreklilikle) çözülen sonuç alınır, ANCAK: uzak sonuç parmağa ulaşıyorsa (kReachRatio, 49 ölü
    // noktadan geri dönüş) ya da kare başı yerel minimum değilse (küçük kaydırma amacı belirgin düşürüyorsa: ölü noktadan çıkış, 52)
    // sıçrama meşrudur ve bekçi karışmaz. Kapatmak için: continuityGuard = false (ölçüm / karşılaştırma).
    static bool continuityGuard;

    // Çağıran sürüklenen grip'i parmağa ZATEN taşımış ve ön-çözüm yamalarını uygulamıştır.
    // frameSub / frameSnap: KARE BAŞI durumu (collectSubgraph + snapshotSubgraph, parmak ve yamalardan ÖNCE) —
    // 2. fazın geçerli başlangıç noktası ve son çaresi (bkz. DragSolver.cpp, 2. faz). Verilmezse o yol kapalı.
    // rawFinger (x, y): sürüklenen ÇİZGİ UCU "nokta şekil üzerinde" ile bir şekle bağlı ve ön-çözüm onu hedefin üzerine
    // İZDÜŞÜRDÜYSE parmağın HAM konumu (50. teknik resim, 2026-11-16, KULLANICI KARARI "önce rayda, olmazsa parmak").
    // 1. faz izdüşülmüş noktada donuk çözülür (oturursa ray yerinde, eski davranış); oturmazsa 2. fazın yumuşak parmak
    // hedefi izdüşülmüş nokta DEĞİL bu ham konumdur — hedef şekil (ray) kendisi oynamak zorundaysa (kulis) parmağın
    // dik bileşeni silinmesin. 2. fazın bütün karşılaştırmaları (kare başı amacı, en iyi geçerli iterasyon) aynı hedefle.
    static Result solveFrame(ShapeBox* box, Shape* moved, ShapeType part,
                             const std::vector<Shape*>* frameSub = nullptr, const std::vector<double>* frameSnap = nullptr,
                             const double* rawFinger = nullptr, const double* bodyFinger = nullptr);
    // bodyFinger (x, y): ÇİZGİ GÖVDEDEN (BODY_LINE) sürükleniyorsa parmağın ham konumu (2026-11-17). 2. fazda çizginin
    // kanalları yumuşak hedef DEĞİL; yerine TUTULAN NOKTA (ShapeBox::bodyDragGrabS / H) parmağa çekilir — bir noktası
    // sabit (krank) çizgi parmağın yönüne döner, bütün pozun hedeflendiği eski hâlde parmağın gerisinde kalıyordu.

    // Ağırlıklar (mutlak değerleri değil ORANLARI önemli — sert kısıtlarla yarışmıyorlar).
    static constexpr double kWIdle       = 1e-3;   // dokunulmayan şeklin kanalı: yerinde kal
    // Sürüklenen (ve ona çakışık) şeklin öteki kanalları: en kolay uyan. 1. fazda dokunulmayan şeklin
    // kayması bu oranla (kWDraggedOwn / kWIdle) doğrusal: ölçüldü (2026-11-16, uçtan sürüklenen çizgi,
    // 12 kare) oran 1e-3 → taban 0.011, 1e-4 → 0.0011, 1e-5 → 1e-4. 2. fazda 1e-6'dan küçüğü krank /
    // piston / kam izlemesini bozuyor (ölçüldü) — o yüzden fazlar ayrı.
    static constexpr double kWDraggedOwn       = 1e-8;   // 1. faz
    static constexpr double kWDraggedOwnPhase2 = 1e-6;   // 2. faz
    static constexpr double kWFinger     = 1e3;    // 2. faz: grip / gövde parmağa
    // DAL HAFIZASI (2026-11-16): tam ölü noktaya oturmuş mekanizmada iki dal amaçça eşit; kıvrımda
    // y ~ √(Δx) olduğundan Δx'teki 1e-15'lik yuvarlama y'yi ~1e-7 öteye geçiriyor ve seçimi o işaret yapıyordu
    // (ölçüldü: makas tam açık, platform −2.7e-7, geri toplamada −30). Kanal başına İZLEYEN ÇAPA
    // (ShapeBox::dragBranchMemory) tutulur; yalnız TEKİL karede (bağımlı sert satır sayısı bu sürükleme yapısının
    // tabanından büyük — ShapeBox::dragRankBaseline — ya da önceki kare öyleydi) faz, dokunulmayan kanallar
    // ÇAPADAN başlatılarak bir kez daha çözülür ve çapaya yakın sonuç seçilir. AMAÇ DEĞİŞMEZ (ağırlıklı eğilim
    // denendi: ayrılış karesinde kararı 2. faz veriyor, parmak ağırlığıyla yarışan eğilim 1e-6'da tutup 1e-7'de
    // tutmuyordu — ölçüldü). Normal karede hiçbir etkisi yok.
    static constexpr double kBranchTrailRatio  = 1e-3;   // çapa mesafesi D × max(1, |x|∞); çapa D…2D geride
    static constexpr double kJumpRatio  = 2.0;    // sürekliliğin bekçisi: sıçrama > oran × parmağın karedeki adımı (ve > kJumpMinRatio × ölçek)
    static constexpr double kJumpMinRatio = 1e-3;
    static constexpr double kReachRatio = 1e-3;   // uzak sonucun parmak farkı ≤ oran × ölçek ise parmağa "ulaşıyor" sayılır
    static constexpr double kBranchDistinctRatio = 1e-4; // iki aday 'farklı dal' sayılır: en büyük fark × max(1, |x|∞)
    static constexpr double kBranchMatchRatio  = 1e-12;  // kayıtlı son değerle eşitlik toleransı × max(1, |x|∞)
    static constexpr double kDependentRowRatio = 1e-8;   // Schur pivotu / satır normu bunun altında: bağımlı satır
    // TABAN YOKLAMASI (Aşama B adım 3, 2026-11-16): yapı İLK KEZ görüldüğünde (dragRankBaseline'da kayıt yok) kare başından
    // 1. faz OTURMAZSA bağımlı satırlar, 1. fazın bütün bilinmeyenleri ε·sin(1.7·j + 0.6) (ε = oran × ölçek) kaydırılmış
    // noktada da sayılır (tek ayrıştırma); daha azsa taban o olur, kare tekil sayılır. Yeniden yüklenen tam açık makas:
    // kare başı 5, yoklama 4 (doğru). KAPILI çünkü yoklama noktası kısıt yüzeyinin DIŞINDA: yalnız yüzey üzerinde bağımlı
    // olan fazlalıklar (kapalı profil, simetri, pah) orada bağımsızlaşıyor — kapısız ölçüldü: altıgen 7 → 6, ayna
    // simetrisi 16 → 15, pahlı profil 13 → 12, tekil kare 165 → 261, hepsi yanlış. Kapılıyken pakette 20 yoklama, yalnız
    // yeniden yüklenen makasta tabanı indiriyor. Denenip BIRAKILANLAR: (1) pivot büyüklüğü — kıvrım satırı 1.5e-12,
    // kalıcı fazlalıklar 3e-13 … 8e-12, ayırt edilemiyor; (2) yüzey ÜSTÜNDE yoklama (2. faz sisteminde gripi ±ε çekip
    // oturtmak, grip sütunları sabit sayılarak) — kare başı ölçümü yüzey dışında (grip parmakta) olduğu için iki ölçü
    // tutarsız: kayış 7 → 6, döndürülmüş profil 55 → 54 yanlış tekil; kare başı benzeri noktada (grip bir adım daha)
    // ölçünce makasta da 5 (kıvrıma yakın ölçü penceresi geniş) — işe yaramadı.
    static constexpr double kRankProbeRatio    = 1e-3;

    // KAZARA BİRLEŞME BEKÇİSİ (2026-11-17, 53. teknik resim — Peaucellier). SİMETRİ TUZAĞI: iki noktanın denklemleri
    // simetrikse (OA = OB, AP = BP, AQ = BQ) ve noktalar bir tekillikte (dörtgen katlanması) çakışırsa, çakışık durumdan
    // başlayan her Gauss-Newton adımı ikisini AYNI yöne taşır — ayrılmazlar; çakışık dal (A = B) geniş bir aralıkta geçerli
    // olduğundan çözüm "oturur", tekillik / kıvrım kurtarması hiç çalışmaz (ölçüldü: parmak geri döndüğünde dörtgen 24 kare
    // α = 0'a kadar katlı kaldı, P x = 52.5 doğrusundan koptu, ret / uyarı 0). Bekçi: sürükleme alt-grafındaki BAĞSIZ iki
    // nokta (aynı çakışıklık grubunda değil, aynı şeklin değil) kabul edilecek çözümde ≤ kCoalesceRatio × ölçek ise ve bu
    // sürüklemede ayrık oldukları (> kCoalesceOpenRatio × ölçek) son kabul edilmiş kare biliniyorsa (ShapeBox::
    // dragOpenSnapshot), aynı faz sürüklenen şeklin dışındaki kanallar O KAREDEN başlatılarak (ve "yerinde kal" hedefi o
    // kare olarak) bir kez daha çözülür; oturur, çifti ayırır ve (2. faz) parmak terimi kötüleşmezse o alınır. Çakışıklığı
    // bir kısıtla zorunlu çiftler hiç ayrık görülmediği için tetiklenmez; kasıtlı birleştirme (parmak noktayı öbürünün
    // üstüne koyuyor) ayrılırsa parmak terimi kötüleşir (1. fazda grip parmakta donuk — ayrılamaz), alınmaz.
    static constexpr double kCoalesceRatio     = 1e-7;   // birleşik: mesafe ≤ oran × max(1, |x|∞)
    static constexpr double kCoalesceOpenRatio = 1e-4;   // ayrık: mesafe > oran × max(1, |x|∞)
    static constexpr int    kCoalesceHistory   = 32;     // açık kare aranırken geriye bakılan kabul edilmiş kare sayısı
    // 2. faz karşılaştırması YALNIZ parmak terimiyle (kWFinger kanalları + yumuşak satırlar): bekçinin çözümünde "yerinde
    // kal" hedefi açık görüntü, adayda katlı kare başı — iki tam amaç farklı hedeflerle tanımlı, karşılaştırılamaz (katlı
    // kare başına göre ölçülürse açılan A ve B ~|AB|/2 uzaklaştığı için katlı aday hep kazanır). Pay: parmak uzaklığında
    // kCoalesceFingerTolRatio × ölçek (ayrılma eşiğinin 1/100'ü). Ölçüldü (Peaucellier dönüşü, parmak 80°): parmak terimi
    // katlı 7.9e-7, açık 9.8e-11 — açık çözüm parmağı daha iyi izliyor.
    static constexpr double kCoalesceFingerTolRatio = 1e-6;

    static constexpr int    kMaxIter         = 40;     // faz başına iterasyon sınırı
    static constexpr double kFeasTolRatio    = 1e-13;  // ölçekli sert artık hedefi × max(1, |x|∞) (koordinat 100 → 1e-11)
    static constexpr double kFeasAcceptRatio = 1e-12;  // yuvarlama tabanı / iterasyon sınırında kabul × max(1, |x|∞)
    static constexpr double kStepTolRatio    = 1e-9;   // "adım ihmal edilebilir" × max(1, |x|∞)
    static constexpr double kObjTolRatio     = 1e-6;   // oturmuşken tam adımın öngördüğü amaç azalması ≤ oran × amaç → yakınsadı
    // 2. faz sonucu kare başından "kötü değil": amaç ≤ (1 + oran) × kare başının amacı (Aşama B, 2026-11-16). kObjTolRatio
    // (1e-6) burada GEVŞEK: ölçüldü, kam stroğun sonunda parmaktan çözülen ve bu tolerans içinde kalan sonuç itici
    // tabanını 1.5e-6 GERİ çekiyordu (grip–parmak uzaklığı 1e-6 artıyordu); kare başından çözüm yerinde kalıyor.
    static constexpr double kObjNoWorseRatio = 1e-9;
    static constexpr double kNuRatio         = 1e-12;  // sert satırın düzenlemesi ν = oran × (Ĵ·D⁻¹·Ĵᵀ)ᵢᵢ (rank eksikliği)
    static constexpr double kInfeasibleRatio = 0.99;   // normal adım doğrusal sert artığı bu oranın altına indiremezse: karşılanamaz
    static constexpr double kTrInitMin       = 1e-3;   // Δ₀ ≥ oran × max(1, |x|∞)
    static constexpr double kTrInitFactor    = 4.0;    // Δ₀ ≥ çarpan × satır başına ölçeklenmiş en büyük sert artık
    static constexpr double kTrMaxRatio      = 10.0;   // Δ ≤ oran × max(1, |x|∞)
    // Sönüm tabanları 1e-6 iken TAM KIVRIMDA (kritik yönde Schur ~0) η = 1e-6 adımı güven bölgesinin %10'una
    // kısıyor, iterasyon başına %10 büyüyerek 40 iterasyon sürünüp oturmuyordu (ölçüldü 2026-11-16: makas tam
    // açık, cihazda ayak 10–20 kare takılı + "çelişiyor"). 1e-9 / 12 deneme: güven bölgesine uyan en küçük sönüm.
    static constexpr double kMuMin           = 1e-9;   // bilinmeyen sönümünün (μ) ilk / en küçük sıfır olmayan değeri
    static constexpr double kEtaMin          = 1e-9;   // sert satır sönümünün (η, Schur köşegenine oranlı) ilk değeri
    static constexpr int    kMuTries         = 12;     // adımı Δ'ya sığdırmak için en çok sönüm artırımı
};

#endif // SIMPLE_SKETCH_DRAGSOLVER_H
