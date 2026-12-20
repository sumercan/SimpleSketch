#ifndef SIMPLE_SKETCH_CONSTRAINTSOLVER_H
#define SIMPLE_SKETCH_CONSTRAINTSOLVER_H

#include <functional>
#include "../ConstraintTypes.h"
#include <vector>
#include <array>
#include <unordered_map>
#include <map>
#include <set>
#include <string>

class ShapeBox;

struct ConstraintSystem {
    std::map<std::pair<Shape*, int>, size_t> indexOf;
    // indexOf'un HIZLI arama kopyası (şekil → kanal başına bilinmeyen sırası, yoksa -1). readChannel
    // artık evalResiduals'ın en sıcak noktası: 28 parçalı çarkta tek ölçü düzenlemesi 30 milyon
    // std::map araması yapıyordu (26. teknik resim). indexOf sıralı dolaşım için duruyor.
    static constexpr int kMaxChannels = 8;
    std::unordered_map<Shape*, std::array<int, kMaxChannels>> slotOf;
    std::vector<double> x;
    std::vector<double> x0;
    std::vector<Shape*> subgraphShapes;
    std::set<Shape*> subgraphSet;
    // Boyu DOĞRUDAN bir ölçüyle belirlenmiş çizgiler — çökme bariyerinden muaf
    // (bkz. ConstraintResiduals.cpp'deki bariyer döngüsü). Kısıtlama listesine bağlı
    // olduğu için çözüm boyunca sabit; kurulumda bir kez doldurulur.
    std::set<Shape*> sizePinnedLines;
    // Boyu KULLANICI kısıtlamasıyla ilişkilendirilmiş çizgiler (şimdilik Eş Uzunluk).
    // Bunlara "uçlar kendi doğrultusunda yerinde kalsın" YUMUŞAK tercihi EKLENMEZ:
    // orada boyun değişmesi kullanıcının AÇIK isteğidir, tercih onunla yarışmamalı.
    // (sizePinnedLines'tan ayrı tutuluyor çünkü o set çökme bariyerini de devre dışı
    // bırakıyor; Eş Uzunluk'ta bariyer istenmeye devam ediyor.)
    std::set<Shape*> lengthCoupledLines;
    // Konumu ZATEN SERT bir kısıtlamayla belirlenen grip'ler (çakışıklık grubu üyeliği,
    // PointOnShape, Sabit Nokta, mesafe ölçüsü). Bunlara "uç kendi doğrultusunda yerinde
    // kalsın" gauge tercihi (kLineGaugeSlideWeight) EKLENMEZ — o tercihin varlık sebebi
    // "hiçbir şeyin belirlemediği serbestlik"tir; sert bir kısıtlamayla yarışması
    // kullanıcının gördüğü bozulmayı üretiyordu (bkz. kLineGaugeSlideWeight yorumu).
    std::set<std::pair<Shape*, ShapeType>> hardPositionedGrips;

    // EN AZ İKİ ORTAK ÇİZGİYE teğet daire ÇİFTLERİ (yani bir SLOT oluşturanlar) —
    // merkez mesafeleri serbest bir gauge'dır
    // (bkz. kCirclePairShrinkKeepWeight). Kısıtlama listesine bağlı olduğu için çözüm
    // boyunca sabit: KURULUMDA BİR KEZ doldurulur.
    //
    // DİKKAT — bu setin var olma sebebi PERFORMANS: ilk uygulamada çiftler her residual
    // değerlendirmesinde yeniden hesaplanıyordu ve test paketi 10 dakikada bitmedi
    // (Jacobian'ın HER sütunu için yeniden kuruluyordu). sizePinnedLines/
    // lengthCoupledLines ile aynı desen.
    std::vector<std::pair<Shape*, Shape*>> tangentCirclePairs;
    // Sürükleme karesi mi (solveConstraints'in `dragging` parametresi)? Paralel satırının
    // ÖLÇEĞİ buna bağlı — bkz. ConstraintResiduals.cpp GC_PARALLEL.
    bool dragging = false;
    // İki katmanlı sürükleme karesi mi (DragSolver::solveFrame)? Orada HER kanalın açık "yerinde kal" çapası
    // (DragSolver::kWIdle) var, yani kLineShrinkKeepWeight'in doldurduğu gauge boşluğu yok; o satır orada
    // yalnız zarar veriyordu (bkz. ConstraintResiduals.cpp, "kısalmasın" satırı). Eski LM yolu (enforceConstraints,
    // dragging = true) bunu true YAPMAZ — orada çapa sertliğe oranlı, gauge yönünde ~0.
    bool idleAnchored = false;
    // ÇİZGİ GÖVDE SÜRÜKLEMESİNDE 2. FAZIN PARMAK HEDEFİ (DragSolver, 2026-11-17): bütün çizgi pozu yerine yalnız TUTULAN
    // NOKTA G = P1 + a·û + h·n̂ (a = s·L₀, P1'den MUTLAK uzaklık) parmağa (bodyGrabFx, bodyGrabFy) çekilir — iki yumuşak
    // satır, ağırlık √kWFinger. Mutlak, çünkü oransal G boyu serbest çizgiyi parmağın İKİ KATI uzatıyordu (ölçüldü: başı
    // orijinde / ucu X ekseninde çizgi, +8 yana → uç +16); mutlakta G boydan bağımsız, boyu zayıf poz hedefi belirler.
    // Yalnız DragSolver 2. faz sisteminde dolu (bkz. DragSolver.cpp buildSys, ConstraintResiduals.cpp sonu).
    Shape* bodyGrabLine = nullptr;
    double bodyGrabAlong = 0.0, bodyGrabH = 0.0, bodyGrabFx = 0.0, bodyGrabFy = 0.0;

    // TEĞET EKLEM: yayın bir UCU, teğet olduğu çizginin bir ucuyla ÇAKIŞIK.
    // Böyle bir eklemde o uç, teğet noktasının TA KENDİSİDİR — yani yayın AÇISI da
    // belirlenmiştir. (arc, yayın hangi ucu, line) üçlüsü olarak saklanır.
    //
    // NEDEN AYRI BİR DENKLEM GEREKİYOR (ölçüldü 2026-09-02): koşul mevcut
    // denklemlerden matematiksel olarak ZATEN çıkar — merkez-doğru mesafesi r ise
    // doğru çemberi TEK noktada keser — ama yalnızca İKİNCİ mertebeden: ucu teğet
    // noktasından kaydırmak |P−C|'yi birinci mertebede değiştirmez. Jacobian bunu
    // GÖREMEZ. Yay dördüncü kanalını (açı) kazandığı anda bu dejenerasyon rank
    // açığına dönüştü: yuvarlatılmış köşeli flanşta 44 bilinmeyene karşı rank 41,
    // yani üç yay "serbest dönebilir" görünüyor ve parça TAM KISITLI sayılmıyordu.
    // Bu satır aynı koşulu BİRİNCİ mertebeden yazar: (P − C) ⟂ çizgi.
    //
    // Kısıtlama listesine bağlı olduğu için çözüm boyunca sabit — kurulumda BİR KEZ
    // doldurulur (tangentCirclePairs ile aynı performans gerekçesi).
    struct ArcTangentJoint { Shape* arc; ShapeType arcGrip; Shape* line; };
    std::vector<ArcTangentJoint> arcTangentJoints;
    // Aynı dejenerasyonun yay-yay biçimi (2026-11-08, üç kollu flanş): ortak uç, iki merkezi
    // birleştiren doğru üzerinde olmalı. Bu satır yokken ölçü düzenlemesi 2.7e-4 artıkta kalıyordu.
    struct ArcArcTangentJoint { Shape* arc; ShapeType grip; Shape* other; };
    std::vector<ArcArcTangentJoint> arcArcTangentJoints;

    // AYNI EKLEMİN PointOnShape BİÇİMİ: çizgi bir daireye/yaya TEĞET ve çizginin bir UCU
    // PointOnShape ile o daire ÜZERİNDE. Uç yine teğet noktasının ta kendisidir, ama bu
    // kez yayın ucu değil ÇİZGİNİN ucu serbest kayıyor: |P−C| = r satırı uç teğet
    // noktasından s kadar kayınca yalnızca s²/(2r) değişiyor.
    //
    // ÖLÇÜLDÜ (2026-11-06, emülatörde bağlantı kolu: R15/R10 göbek, 60 aralık, iki dış
    // teğet, uçlar PointOnShape ile göbeklerde): çizgiler TAM teğet (dikme ayağı
    // kuramsal teğet noktasıyla birebir) ama UÇLAR çizgi boyunca 0.005–0.010 kayık
    // duruyordu — s = 0.01'in artığı 3e-6, float32 saklamanın tabanında. Parça TAM
    // KISITLI (yeşil) görünüyordu. CNC'de binde bir isteniyor; bu on katı.
    // Satır aynı: (P − C) · (çizgi doğrultusu) = 0.
    struct LineEndTangentJoint { Shape* line; ShapeType lineEnd; Shape* circle; };
    std::vector<LineEndTangentJoint> lineEndTangentJoints;
};

class ConstraintSolver {
public:
    static constexpr double kJacobianEps = 1e-3;
    static constexpr double kLambdaInit = 1e-6;
    static constexpr int kMaxIterations = 30;
    // Sürükleme çözümünden sonraki cilalama (çapası her adımda azalan) adım sınırı (bkz. solveConstraints).
    static constexpr int kDragPolishIterations = 15;
    static constexpr int kMaxLambdaRetries = 12;
    static constexpr double kConstraintConflictThreshold = 1.0;

    // Yayın SÜPÜRME kanalının (bkz. channelCountFor, kanal 4) alt/üst sınırı, radyan.
    // LM deneme adımında yarıçapın 1e-3 tabanıyla AYNI yerde uygulanır.
    //
    // NEDEN: süpürme serbest bırakıldığında en-küçük-kareler onu sıfıra ya da 2π'ye
    // sürükleyerek yayı YOK EDEBİLİR (yay görünmez olur, üstelik Arc::fromJson süpürmeyi
    // start/end noktalarından geri türettiği için 0 ya da 2π kaydedilemez bile —
    // `sweepAngle <= 0 ise += 2π` kuralı işareti geri döndürür). Sınır, süpürmeyi
    // geometrik olarak anlamlı aralıkta tutar; kanal zaten yalnızca İKİ UCU DA sert
    // konumlandırılmış yaylarda açıldığı için normal çalışmada bu tabana hiç
    // değinilmez (çözüm uç denklemlerinden gelir).
    static constexpr double kMinArcSweep = 0.02;   // ~1.15°

    // "Kısıtlamalar GERÇEKTEN sağlandı mı?" ölçütü — alt-graf AÇIKLIĞINA oranlı.
    //
    // NEDEN AYRI BİR EŞİK: `kConstraintConflictThreshold` (MUTLAK 1.0) bir REDDETME
    // eşiğidir ve öyle kalmalı — meşru ama büyük bir geometrik değişim tek çağrıda
    // yakınsamayabilir, onu reddetmek istemiyoruz. Ama 1.0'ın ALTINDA kalan her şeyi
    // "tamam" saymak, GERÇEK bir çelişkiyi SESSİZCE kabul etmek demekti.
    //
    // ÖLÇÜLDÜ (2026-09-04, kullanıcının `mod95_2685_943` dosyası): çember içine
    // çizilmiş altıgen + altı yuvarlatılmış köşe, ~31 birim açıklık. Altıgenin
    // üst/alt kenarları arasına 26.85 dikey ölçüsü konmuş, ama yayların DONDURULMUŞ
    // süpürme açısı 26.84'e karşılık geliyordu. Sistem AŞIRI KISITLI (4 fazla denklem);
    // çözücü artığı 3.78e-03'te platoya oturtup farkı tüm kısıtlamalara serpiştiriyordu:
    //     gerçek yükseklik 26.848571 (hedef 26.850000, sapma 1.4e-03)
    //     "yatay" kenarın eğimi 4.5e-04, çakışıklık açıklığı 6.6e-04,
    //     yarıçap 5.675821 (hedef 5.675000)
    // Kullanıcı bunu CNC çıktısında gördü ve *"bu binde ikilik sapma neden oluyor?"*
    // diye bildirdi. Uygulama ise 19 şeklin 19'unu da TAM KISITLI (yeşil) işaretleyip
    // hiçbir uyarı vermiyordu (3.78e-03 ≪ 1.0).
    //
    // DEĞERİN SEÇİMİ: aynı dosyada süpürme kanalı açıldıktan sonra ulaşılan artık
    // 1.7e-07 (açıklığa oranı 5.4e-09). Geometri float saklandığı için (15 birim
    // büyüklükte ulp ≈ 1e-06) ~100 satırlık bir sistemde taban ORAN ~1e-06
    // civarındadır; 1e-05 onun bir kat üstünde, gerçek çelişkinin (1.2e-04) ise bir
    // kat altında duruyor.
    //
    // 1e-5 → 1e-6 (2026-11-26, KULLANICI KARARI; rastgele senaryo üreteci, docs/history/h6). Geometri artık DOUBLE
    // saklanıyor; yukarıdaki float tabanı gerekçesi geçersiz. 1e-5 büyük parçada CNC hedefinin (1e-3) üstüne çıkıyordu:
    // tohum 4'te Dikey → Yatay çevrilen çizgi zincirin ucunda 4.2e-3 bıraktı, "tutarlı" sayılıp uyarısız kabul edildi;
    // tohum 11'de bozuk Yuvarlat 1.9e-3 ile geçti. Double'da tutarlı çözüm ~1e-9'a iner; uzun zincirde LM 1e-5 mertebesinde
    // takılabiliyor → 1e-6 × açıklık iki yandan da ≥ 10 kat pay. Değişince paket 7545/7545 (hiçbir test kırılmadı).
    //
    // NOT: bu eşik hiçbir isteği REDDETMEZ — yalnızca kullanıcıya BİLDİRİR. Geometri
    // ulaşılan en iyi hâlinde commit edilir (geri sarılmaz), çünkü "elden geldiğince
    // oturmuş + uyarı", "hiç değişmemiş + uyarı"dan daha kullanışlıdır.
    static constexpr double kConstraintInconsistentRatio = 1e-6;
    // recalculateAll'da donuk süpürme modelinin "yeterince oturdu" eşiği (açıklığa oranlı). Bunun
    // üstündeyse serbest süpürme yedeği de denenir, iyisi tutulur. Eskiden yedek yalnız TUTARSIZLIK
    // eşiğinde (1e-5) deneniyordu; donuk modelin altında kalan uzlaşma CNC için çok gevşekti
    // (2026-11-12, 33. teknik resim: döndürülmüş anahtar deliklerinde kanal deliğe yaklaşınca kopya
    // yay uçları izleyemiyor, geometri 4e-5 kayık, yeşil, uyarısız).
    static constexpr double kConstraintPrecisionRatio = 1e-7;
    // Donuk kısıt ekleme sonucunun donmasız cilalanma eşiği (açıklığa oranlı; recalculateAll'un ulaştığı düzey ~1e-12).
    // Üstündeyse oturum, dosya açılınca ulaşılacak çözüme kadar yakınsatılır (bkz. solveAndCommitOrReject).
    static constexpr double kPolishRatio = 1e-9;

    // Sürüklemenin BİRİNCİ FAZI "gerçekten oturdu mu?" sorusunun ölçütü — kısıtlama
    // residual'ının, çözülen alt-grafın AÇIKLIĞINA (bounding-box köşegeni) oranı.
    //
    // NEDEN BİR ORAN, MUTLAK BİR EŞİK DEĞİL: residual DÜNYA BİRİMİNDEDİR. Aynı eskiz
    // iki kat büyük çizilirse residual de iki katına çıkar. Bu soru eskiden
    // `kConstraintConflictThreshold` (MUTLAK 1.0) ile soruluyordu, dolayısıyla cevabı
    // ÇİZİMİN BÜYÜKLÜĞÜNE bağlıydı: büyük çizimlerde birinci faz kapıda kalıp SERBEST
    // ikinci faza düşüyor ve ölçüler oturuyordu; küçük çizimlerde AYNI BAĞIL HATA
    // eşiğin altına düştüğü için ikinci faz HİÇ ÇALIŞMIYOR, gevşek sonuç sessizce
    // commit ediliyordu.
    //
    // ÖLÇÜLDÜ (2026-09-02, kullanıcının `mod95_deneme` dosyası — çember içine çizilmiş
    // altıgen + iki kollu slot, ~31 birim açıklık; kolun ucu 0.5 birim sürükleniyor):
    // aynı eskiz ve aynı jest, yalnızca çizim ÖLÇEĞİ değiştirilerek —
    //     ölçek ×0.5 / ×1  → residual 0.29 / 0.58  (< 1.0) → 2. faz ÇALIŞMAZ → boy hatası %4.87
    //     ölçek ×2 ve üstü → residual 1.16 ve üstü (> 1.0) → 2. faz çalışır  → boy hatası %0.07
    // Yani 9.430 uzunluk ölçüsü verilmiş kol sürüklendikten sonra 9.889 oluyor ve
    // sürükleme UYARISIZ KABUL EDİLİYORDU. Kullanıcı bunu *"kısıtlamalar tekrar geldi
    // ancak ölçülere baktığımda kısıtlama doğru yerde değildi"* diye bildirdi.
    //
    // DEĞERİN SEÇİMİ: test paketindeki 2857 sürükleme çağrısında bu oranın dağılımı
    // ölçüldü — medyan 2.9e-09, p90 5.7e-04; hatalı senaryo ise 1.9e-02. 1e-3 ikisinin
    // ARASINDA duruyor: iyi yakınsamış karelerde ikinci faz atlanmaya devam ediyor
    // (çağrıların yalnızca %4.6'sı ek bir geçiş yapıyor), gevşek kalanlar yakalanıyor.
    //
    // NOT: bu ölçüt yalnızca "ikinci fazı da dene" kararını verir. REDDETME kararı
    // hâlâ `kConstraintConflictThreshold` ile verilir — yani bu değeri sıkılaştırmak
    // hiçbir sürüklemeyi reddedilir hale GETİRMEZ.
    //
    // 2026-11-14 (43. teknik resim): 1e-3 → 1e-8. Sürükleme çözümü artık cilalanıyor (bkz.
    // solveConstraints) — erişilebilir kare 1e-9 düzeyine iner; 1e-3 × açıklık (~0.2) ise parmakta
    // dondurulmuş, ERİŞİLEMEYEN bir kareyi "oturdu" sayıp 0.1 boy / 0.06 eğim hatasıyla kabul
    // ediyordu. Artık o kare ikinci faza (parmağın izdüşümü) düşer.
    static constexpr double kDragConvergedRatio = 1e-8;
    // Tikhonov çapa teriminin ORANI — artık SABİT bir büyüklük DEĞİL, her bilinmeyenin
    // kendi JtJbase[i][i]'siyle (kısıtlamalardan gelen, dünya ölçeğinden bağımsız O(1)
    // katkı) çarpılıyor (bkz. solveConstraints). Bu yüzden dünya ölçeğine göre kalibre
    // edilmesi GEREKMİYOR — eski `kAnchorWeightSq` (mutlak sabit) aynı değeri
    // (1e-4) korudu ama artık BİR ORAN, bir mutlak ağırlık değil (2026-08-26,
    // deneysel doğrulama: CONTEXT.md "kAnchorWeightSq kalibrasyonu").
    static constexpr double kAnchorWeightRatio = 5e-5;

    // SÜRÜKLEMEDE, parmağın altındaki şekil DIŞINDAKİ ("boştaki") şekillerin çapa
    // teriminin çarpanı.
    //
    // NEDEN: çapa ağırlığı bilinmeyenin KENDİ sertliğine oranlı. Bir şeklin konumu
    // yalnızca "sonsuz doğru" belirleyen kısıtlamalarla (Yatay/Dikey/Paralel/Açı/
    // PointOnShape) tutuluyorsa, o şeklin doğrultu boyunca kayması ve hatta topluca
    // ötelenmesi neredeyse SERBEST kalır; çapa oradan sıfıra indiği için en-küçük-kareler
    // istenen hareketi DOKUNULMAYAN şekillere de yayar. Kullanıcı bunu "bir çizgiyi
    // oynatınca öteki çizgi de absürd hareket ediyor" diye bildirdi (2026-08-28) ve
    // önceki üç tur belirtiyi ÜRETEMEDİĞİ için kaçırdı: repro'lar hep BAĞLI ucu ya da
    // gövdeyi sürüklüyordu, kullanıcı ise SERBEST ucu sürüklüyordu.
    // ÖLÇÜM (yatay taban + PointOnShape ile bağlı iki çizgi, 60° açı + Paralel,
    // a1'in serbest ucu 12 karede +60 birim çekiliyor): çarpansız hâlde DOKUNULMAYAN
    // taban 17.4 birim aşağı iniyor ve öteki çizgi onunla gidiyor; çarpan 20 ile taban
    // 0.26 birimde kalıyor ve sürüklenen çizgi tabana bağlı ucundan KAYARAK parmağı
    // takip ediyor (doğru davranış).
    //
    // NEDEN MUTLAK BİR TABAN DEĞİL: "diagScale'e taban koy" varyantı ölçüldü ve
    // ELENDİ — hem belirtiyi düzeltmiyor (taban hâlâ 15-17 birim iniyordu) hem de
    // sürüklemeyi kilitliyordu (hedef 300'e giden uç 150'de kalıyordu).
    // NEDEN İKİ YÖNLÜ "boştaki çizginin boyu korunsun" satırı DEĞİL: o da denendi,
    // 5 test kırıyor — çakışık bir uç çekilince komşu çizginin boyunun değişmesi
    // MEŞRU (tanım gereği), tercih onunla çatışıyor.
    // Kalibrasyon: test paketi 60'a kadar TAMAMEN yeşil, ilk kırılma 80'de
    // ("sağ kenar sürükleme sonrası hâlâ dikey"); 40 seçildi (2× pay). Ölçülen
    // taban kayması: çarpansız 17.4 / 20'de 1.76 / 40'ta 0.95 / 60'ta 0.67 birim.
    static constexpr double kIdleAnchorMultiplier = 40.0;

    // SÜRÜKLEMEDE, parmağın altındaki şeklin KENDİ serbest kanallarının çapa çarpanı
    // (kIdleAnchorMultiplier'ın karşı yüzü, 2026-11-04).
    //
    // NEDEN: çapa en-küçük-kareler'de bir YARIŞ terimidir — boştaki taban 40× çapayla
    // tutulsa bile, sürüklenen çizginin kaymak ZORUNDA olan ucu kendi (1×) çapasıyla
    // direnir ve uzlaşma gereken hareketin bir kısmını dokunulmayan şekle verir.
    // Kayan uç bir Paralel'e bağlıysa sertliği (dolayısıyla çapası) ~1000× büyür —
    // Paralel artığı UZUNLUK² biriminde (sinθ·La·Lb) — ve 40× takviye bunu
    // karşılayamaz. Ölçüldü (yatay taban + tabana bağlı iki çizgi, 60° Açı + Paralel,
    // a1'in serbest ucu 12 karede +60; sürüklenen grip donukken boy tercihleri de
    // eklenmiyor): taban kayması çarpan 1 → 1.83, 0.1 → 0.20, 0.01 → 0.021,
    // 1e-3 → 0.002 birim. (Boy tercihleri düzeltilmeden 1e-3 tek başına 0.32 veriyor:
    // ikisi birlikte gerekli.)
    // Kalibrasyon: test paketi 1e-5 … 1 aralığında TAMAMEN yeşil, ilk kırılma 1e-6'da
    // ("Köşeyi dışarı çekmek çokgeni BÜYÜTMELİ" — çapasız kalan şeklin gauge'ı
    // belirsizleşiyor); 1e-3 seçildi (kırılmaya 1000× pay).
    // ELENEN: Paralel artığını uzunluk birimine çekmek (÷√(La·Lb)) birinci fazı
    // yakınsatıyordu ama Paralel'in reddetme eşiğini ~60× gevşetiyordu (60 birimlik
    // çizgide 0.9°'lik sapma 1.0'ın altına düşer) — kapsam dışı bırakıldı.
    static constexpr double kDraggedAnchorMultiplier = 1e-3;
    // İkinci fazda (hiçbir kanal donmadan) SÜRÜKLENEN GRIP'in kanallarının çapa çarpanı: grip
    // parmağa çekilir, boştakiler (×40) onu durduramaz. Cilalama bunu da zayıflatır, sonuç
    // parmağın erişilebilir kümeye izdüşümüdür (bkz. solveConstraints).
    static constexpr double kDragFingerPullMultiplier = 1e3;
    static constexpr double kCollapseFloorRatio = 0.05;
    static constexpr double kCollapseWeight = 20.0;

    // Bir kullanıcı işlemi boyunca çökme bariyerinin referans boylarını tutar (bkz.
    // ConstraintResiduals.cpp'deki ÇÖKME BARİYERİ ve ShapeBox::collapseRefLen). İç içe
    // kapsamlar dıştakini kullanır: tek işlem içinde birden çok çözüm denemesi aynı
    // referansı görür.
    struct CollapseRefScope {
        ShapeBox* box;
        bool owner;
        std::unordered_map<const Shape*, double> map;
        explicit CollapseRefScope(ShapeBox* b);
        ~CollapseRefScope();
    };

    // Bu şekil bir DAİRE mi (Arc ya da Ring)?
    //
    // Bu soru kodun on ayrı yerinde `channelCountFor(s) == 3` ile soruluyordu.
    // Yay DÖRDÜNCÜ bir kanal (başlangıç açısı) kazanınca o eşitlik YALAN söyler
    // hale geldi: Eş Yarıçap / Eş Merkezli / Teğet / Yarıçap ölçüsü ve yarıçapın
    // çökme bariyeri yayı sessizce "daire değil" sayardı. Anlam bu yüzden kanal
    // sayısından AYRILDI (2026-09-02).
    static bool isCircleLike(Shape* s);
    static int channelCountFor(Shape* s);
    static double liveChannel(Shape* s, int ch);
    static double frozenLineLen(Shape* s);
    static bool gripChannels(Shape* s, ShapeType type, int& chX, int& chY);
    static double readChannel(Shape* s, int ch, const ConstraintSystem& sys, const std::vector<double>& x);
    static void readGripXY(ShapeBox* box, Shape* s, ShapeType type, const ConstraintSystem& sys,
                           const std::vector<double>& x, double& outX, double& outY);

    static void collectSubgraph(ShapeBox* box, Shape* anchor, std::vector<Shape*>& outShapes);
    // Alt-grafta KONUMU bilerek sabitleyen bir kısıtlama var mı (GC_FIXED_POINT ya da
    // pinli bir çakışıklık grubu)? Rijit ötelemeler bunu SORMAK ZORUNDA: sabitlenmiş bir
    // alt-grafı topluca kaydırmak, o sabitleyiciyi sessizce EZER.
    static bool subgraphHasPositionAnchor(ShapeBox* box, const std::vector<Shape*>& subgraph);

    // "SLOT çifti": EN AZ `minSharedTangents` ortak çizgiye teğet daire/yay çiftleri.
    // Hem çember gauge'ı (kCirclePairShrinkKeepWeight) hem de ÇÖKME KORUMASI bunu kullanır.
    //
    // VARSAYILAN 2'DİR ve çözücünün SICAK YOLUNDA öyle kalmalı (bkz. fonksiyonun
    // içindeki perf notu: tek raya teğet 60 daire → 1770 çift). `1` YALNIZCA tek atımlık
    // bir kullanıcı eyleminde, ÇÖKEN çifti bulmak için geçerlidir (GeometricConstraints::
    // addTangent) — orada sonuç her Jacobian sütununda değil, eylem başına BİR kez
    // hesaplanır.
    // `onlyWith`: verilirse YALNIZCA bu şekli içeren çiftler üretilir. Çift sayımını
    // C(n,2)'den O(n)'e indirir — `minSharedTangents = 1` ile birlikte şart: tek raya
    // teğet 250 daireli perf sahnesinde filtresiz sayım tek başına test paketine
    // 2 saniye ekliyordu (ölçüldü).
    static void collectSlotPairs(ShapeBox* box, const std::set<Shape*>& subgraphSet,
                                 std::vector<std::pair<Shape*, Shape*>>& out,
                                 int minSharedTangents = 2, Shape* onlyWith = nullptr);
    // Alt-grafın geometrisini kaydeder / geri yükler. Bir işlem "başarılı" görünüp
    // geometriyi YOK ETTİĞİNDE geri dönebilmek için (bkz. addCoincidentToAxis'teki
    // çökme koruması). commitConstraintSystem ile AYNI tip-dağıtımını kullanır.
    static std::vector<double> snapshotSubgraph(const std::vector<Shape*>& subgraph);
    static void restoreSubgraph(const std::vector<Shape*>& subgraph, const std::vector<double>& snap);
    static bool isDragChannelFixed(Shape* s, int ch, ShapeType draggedPart);
    // `freeArcSweeps`: yayların SÜPÜRME kanalını (4) bilinmeyen yapar. VARSAYILAN
    // false'tur ve öyle kalmalı — bkz. solveConstraints'in aynı adlı parametresi.
    static void buildUnknownVector(ShapeBox* box, Shape* anchor, Shape* fixedShape, bool wholeShapeFixed,
                                   ShapeType fixedPart, ConstraintSystem& sys,
                                   bool freeArcSweeps = false);

    static bool solveLinearSystemN(std::vector<std::vector<double>> A, std::vector<double> b,
                                   std::vector<double>& outX);

    // Renk-tabanlı seyrek Jacobian inşası (bkz. ConstraintSolver.cpp) — HER
    // bilinmeyenin "renk"ini (aynı anda güvenle pertürbe edilebilecek bilinmeyenler
    // aynı renkte) ve hangi şekle ait olduğunu hesaplar. Test harness'inin (tests/
    // solver_test) renklendirme DEĞİŞMEZİNİ ("aynı renkteki hiçbir iki bilinmeyen
    // ortak bir residual satırını paylaşmaz") doğrudan doğrulayabilmesi için PUBLIC.
    static void buildJacobianColoring(const ConstraintSystem& sys,
                                      const std::vector<std::vector<Shape*>>& rowDeps,
                                      std::vector<int>& colorOf, int& numColors,
                                      std::vector<Shape*>& shapeOfUnknown);

    // Tanımı ConstraintResiduals.cpp'de (sınıfın geri kalanı ConstraintSolver.cpp'de):
    // tüm kısıtlama denklemleri orada; yeni kısıtlama tipi eklerken açılacak dosya odur.
    // outRowDeps (isteğe bağlı, varsayılan nullptr — mevcut TÜM çağıranlar etkilenmez):
    // dolu geçilirse F ile AYNI uzunlukta bir vektöre, her satırın hangi şekil(ler)e
    // bağlı olduğu (residual denklemine giren gc.shape/gc.shapeB, coincident üyesi vb.)
    // yazılır — GERÇEK residual DEĞERİ hesabını hiç etkilemez, sadece yan bir kayıt.
    // Renk-tabanlı (graph-coloring) seyrek Jacobian inşası (solveConstraints) bunu
    // kullanır (bkz. CONTEXT.md "Sparse Jacobian").
    // outSoftRows (isteğe bağlı): F ile AYNI uzunlukta, her satırın YUMUŞAK olup
    // olmadığını (1/0) bildiren yan kanal. Yumuşak satır bir KISITLAMA değil, çözümün
    // kalan serbestliğini doldurmak için bir TERCİHTİR (şu an yalnızca GC_ANGLE'ın
    // "döndürülen çizginin boyu değişmesin" terimi). LM iterasyonu onları normal
    // satırlar gibi minimize eder — ama çelişki ÖLÇÜMÜNE (residualNorm) ve DOF/rank
    // hesabına (updateFullyConstrainedFlags) GİRMEZLER: aksi halde karşılanamayan bir
    // tercih sahte bir "kısıtlamalar çelişiyor" reddine ya da sahte bir "tam kısıtlı"
    // (yeşil) göstergesine yol açardı.
    static void evalResiduals(ShapeBox* box, const ConstraintSystem& sys,
                              const std::vector<double>& x, std::vector<double>& F,
                              std::vector<std::vector<Shape*>>* outRowDeps = nullptr,
                              std::vector<char>* outSoftRows = nullptr);

    // GC_ANGLE'ın yumuşak "boyu koru" teriminin ağırlığı. Çapa teriminden
    // (kAnchorWeightRatio) ONLARCA kat güçlü — böylece BAŞKA hiçbir kısıtlamanın
    // belirlemediği bir dönmede çizgi rijit döner (boyu korunur) — ama gerçek
    // kısıtlamaların (1.0 ağırlıklı) yanında zayıf kalır: sert kısıtlamalar boyu
    // değişmeye ZORLUYORSA (örn. tabanı yatay, iki taban açısı 45° olan bir üçgende
    // kenarların taban/√2 olma zorunluluğu) tercih geri çekilir.
    static constexpr double kAngleLengthKeepWeight = 0.1;

    // GC_ANGLE'ın "pivot (menteşe) çözümün başındaki yerinde kalsın" teriminin ağırlığı.
    //
    // Bu satırlar bir DENKLEM değil, bir TERCİHTİR: açı verilince kullanıcı çizginin
    // menteşesinden DÖNMESİNİ bekler, tümden ötelenmesini değil. Ama pivot'un konumu
    // BAŞKA kısıtlamalarla belirlenmiş olabilir; o zaman sert bir "yerinde kal" satırı
    // fazladan, çelişkili bir konum kısıtına dönüşür. Bu tuzağa ÜÇ KEZ düşüldü:
    //   - 2026-08-27: pivot bir çakışıklık grubunun üyesiyken (köşe orijine pinlenince
    //     çakışık köşeler BİRBİRİNDEN KOPUYORDU) → grup üyeliği dışlandı,
    //   - 2026-08-28: pivot PointOnShape ile bir şekle bağlıyken (kaburgalı köşebent
    //     senaryosu) hâlâ ekleniyordu. İki sonucu vardı: (a) iki satır global ÖTELEMEYİ
    //     yok ettiği için rank şişiyor ve parça, konumu HÂLÂ serbestken "tam kısıtlı"
    //     (yeşil) görünüyordu; (b) meşru bir Sabit Nokta isteği, ötelemeye BİREBİR karşı
    //     koydukları için sahte çelişkiyle reddediliyordu (ölçülen residual 5.073 = tam
    //     olarak istenen ötelemenin uzunluğu).
    // Dışlama listesini her seferinde genişletmek yerine satırlar YUMUŞAK yapıldı:
    // tercih olarak çalışmaya devam ediyor ama (a) çelişki ölçümüne, (b) DOF/rank
    // hesabına girmiyor — yani ne sahte çelişki ne sahte yeşil üretebiliyor.
    static constexpr double kAnglePivotKeepWeight = 0.5;
    // Eksene açı: iki ucun eksene uzaklık farkı boyun bu oranından küçükse (≈0.57°'den paralele yakın) menteşe "yakın uç"
    // yerine yön uyumuyla seçilir (bkz. ConstraintResiduals, metamorfik tohum 120).
    static constexpr double kAxisHingeTieRatio = 1e-2;

    // solveAndCommitOrReject'in TEK bir LM çağrısıyla yetinmemesi için: büyük bir
    // geometrik değişim gerektiren MEŞRU bir kısıtlama tek çağrıda yakınsamayabilir.
    // Ölçülen örnek (2026-08-28, kaburgalı köşebent): iki kaburgayı paralel yapmak
    // GEÇERLİ bir istek (8 çağrı sonunda tam paralele oturuyor) ama ilk çağrı
    // residual'ı 4.795'te bırakıyordu — eşiğin (1.0) üstünde olduğu için istek SAHTE
    // çelişkiyle reddediliyordu. Sürüklemede bu görünmez (her dokunma karesinde
    // yeniden çözülüyor); kısıtlama eklemede tek atış olduğu için görünür hale gelir.
    static constexpr int kMaxExtraSolvePasses = 12;
    // Ek geçişler ancak residual GERÇEKTEN düşüyorsa sürdürülür. Gerçek bir çelişkide
    // residual PLATOYA oturur (ölçüldü: 5.0729, 5.0729, 5.0729 ...) ve döngü hemen
    // kesilir — yani gerçek çelişkiler hâlâ hızlıca reddedilir.
    static constexpr double kMinSolveProgressRatio = 0.95;

    // Bir çizginin gereksiz yere KISALMASINA direnen yumuşak tercihin ağırlığı (kAngleLengthKeepWeight ile aynı ruhta, ama TÜM çizgiler için —
    // tek bir kısıtlama tipine bağlı değil).
    //
    // NEDEN GEREKLİ: bir Line'ın 4 bilinmeyeni var ama üzerindeki kısıtlamaların
    // ÇOĞU (Teğet, Paralel, Yatay/Dikey, Açı) yalnızca SONSUZ doğruyu belirler —
    // yani "uçları kendi doğrultusunda kaydırmak/kısaltmak" hiçbir sert denklemin
    // görmediği bir SERBESTLİK (gauge) olarak kalır. Bu yönde geri çağırıcı bir terim
    // olmayınca büyük bir yeniden çözümde en-küçük-kareler segmenti keyfî biçimde
    // kısaltabiliyordu. Ölçülen gerçek örnek (2026-08-28, kullanıcı bildirimi:
    // "dairelerden birisinin teğet noktasından birisi koptu"): iki daireye teğet iki
    // çizgiye Paralel verilince ikinci çizgi ORTA NOKTASI SABİT kalarak 125 birimden
    // 11.5 birime çöktü. Teğetlik matematiksel olarak HÂLÂ sağlanıyordu (sonsuz
    // doğruya göre ölçülür) ama görünen parça dairelerden uzaklaştığı için kullanıcı
    // "koptu" olarak gördü; dahası çizgi artık daireleri kesmediğinden Kırp kesecek
    // sınır bulamayıp çizginin TAMAMINI siliyordu.
    //
    // NEDEN ÇAPA TERİMİ YETMİYOR: kAnchorWeightRatio bilinmeyenin KENDİ SERTLİĞİNE
    // oranlı bir ağırlık. Serbestlik (gauge) yönünde kısıtlamaların sertliği ~0
    // olduğu için çapa ağırlığı da ~0'a iniyor — yani tam da geri çağırıcı bir terime
    // İHTİYAÇ DUYULAN yönde hiçbir şey yok. Bu satır o boşluğu dolduruyor.
    //
    // NEDEN TEK YÖNLÜ (yalnızca KISALMAYA direnç): iki yönlü bir "boyu koru" terimi,
    // uzamayı da cezalandırdığı için meşru bir uzamada (uzatılmış bir uç taşınan
    // sınırı takip ederken) diğer ucu peşinden sürüklüyordu. Oysa bozulmanın yönü
    // TEK: gereksiz KISALMA segmenti değme/kesişim noktalarından uzaklaştırıyor.
    // Uzamanın böyle bir zararı yok, o yüzden serbest bırakılıyor.
    //
    // NEDEN ZAYIF BİR TERİM YETMİYOR: bu yönde hedef fonksiyon DÜZ (teğet ve paralel
    // residual'ları ölçek-bağımsız), yani kısalmayı iten bir gradyan yok — çökme,
    // çözücünün izlediği YOLUN artığı ve düz yönde geri çağırıcı kuvvet olmadığı için
    // kendiliğinden geri dönmüyor. Zayıf bir terim doğru minimumu gösterir ama LM
    // adım/residual eşiklerine takılmadan oraya yakınsayamaz; ampirik olarak 0.005'e
    // kadar olan ağırlıklar çökmeyi HİÇ toparlamadı, 0.1 toparladı.
    //
    // Yumuşak satır olduğu için: (a) çelişki ölçümüne (residualNorm) girmez,
    // (b) DOF/rank sayımına girmez — yani hiçbir şekli yanlışlıkla "tam kısıtlı"
    // (yeşil) göstermez. Boyu bir ölçüyle (Uzunluk / kendi uçları arası H-V-düz
    // mesafe) belirlenmiş çizgilere EKLENMEZ: orada zaten sert bir denklem var.
    static constexpr double kLineShrinkKeepWeight = 0.1;

    // Aynı serbestliğin (gauge) İKİNCİ yüzü: uçların doğrultu boyunca KAYMASI/UZAMASI.
    // kLineShrinkKeepWeight bilinçli olarak TEK YÖNLÜDÜR (yalnızca kısalmaya direnir),
    // çünkü iki yönlü bir "boyu koru" terimi iki ucu birbirine bağlayıp meşru bir
    // uzamada (uzatılmış uç taşınan sınırı takip ederken) diğer ucu sürüklüyordu.
    // Ama tek yönlü olması UZAMA tarafını tamamen düzenlenmemiş bırakıyordu: kullanıcı
    // bildirimi (2026-08-28) — yatay bir çizgiye iki açılı çizgi PointOnShape ile
    // bağlanıp başlangıç noktası orijine çakıştırılınca YATAY ÇİZGİ 151.6'dan 415.6
    // birime UZUYORDU (sonra sürüklemeyle 435'e).
    //
    // Bu terim UÇ BAŞINA ve DECOUPLED'dır: her uç, çizginin kendi doğrultusunda
    // bulunduğu yerde kalmayı tercih eder. Sert bir kısıtlama bir ucu çektiğinde
    // ötekini PEŞİNDEN SÜRÜKLEMEZ (kLineShrinkKeepWeight'in yapamadığı şey budur),
    // bu yüzden iki yönlü olabilir. Ağırlığı KÜÇÜK tutulur: bir ucu belirli bir
    // konuma taşıyan sert kısıtlamalarla (Coincident, Sabit Nokta) yarışmamalı —
    // ölçülen sınır 0.02'den itibaren o testleri kırıyor.
    static constexpr double kLineGaugeSlideWeight = 0.005;

    // ÇEMBER ÇİFTİ gauge'ı — kLineShrinkKeepWeight'in daire karşılığı (2026-09-01).
    // ORTAK bir çizgiye TEĞET iki dairenin MERKEZ MESAFESİ hiçbir denklemin görmediği
    // bir serbestliktir: teğet residual'ı (|d| - r) ölçek-bağımsızdır, iki merkezi
    // birbirine yaklaştırmayı cezalandıran hiçbir gradyan yoktur. Çapa terimi de burada
    // işe yaramaz (sertliğe oranlı olduğu için serbest yönde ~0'a iner) — kLineShrink'in
    // varlık gerekçesiyle BİREBİR aynı durum.
    //
    // ÖLÇÜLEN KULLANICI SENARYOSU (2026-09-01, eğik slot): iki daire + iki teğet çizgi +
    // eş yarıçap; birinci merkez X eksenine çakışık, sonra İKİNCİ merkez de X eksenine
    // çakışık yapılınca çözücü İKİ DAİREYİ AYNI NOKTAYA getiriyordu (c1=c2=(116.36,0),
    // merkez arası 193 → 0). Çökmüş durum matematiksel olarak GEÇERLİ bir çözüm — iki
    // çakışık daireye ortak teğet çizmek her zaman mümkün — ama kullanıcının çizdiği
    // şekil yok oluyor ve sahne tekilleşiyor (sonraki her sürükleme "çelişki" veriyor).
    //
    // TEK YÖNLÜ (yalnızca YAKINLAŞMAYA direnir): daireleri bilerek uzaklaştırmak meşru.
    static constexpr double kCirclePairShrinkKeepWeight = 0.1;

    // `extraCirclePairGauge`: bu çözüme ÖZGÜ, geçici çember-çifti gauge satırları
    // (bkz. kCirclePairShrinkKeepWeight). Kalıcı kural "en az İKİ ortak teğet" diyor
    // çünkü onu gevşetmek çözücünün sıcak yolunda çift sayısını patlatıyor; ama TEK
    // ortak çizgiye teğet iki daire de çökebiliyor (ölçülen kullanıcı senaryosu:
    // GeometricConstraints::addTangent). Bu parametre, çöktüğü ÖLÇÜLMÜŞ çifti yalnızca
    // o tek yeniden-çözümde gauge'a eklemeye yarar — kalıcı kural değişmez.
    // `freeArcSweeps`: yayın SÜPÜRME açısını da bilinmeyen yapar (kanal 4).
    //
    // NEDEN VARSAYILAN false: donuk süpürme MODELİ çoğu zaman DOĞRUDUR ve istenendir —
    // kırpılmış iki dairenin uçları birbirine çakışıkken biri taşınınca öteki RİJİT
    // ötelenmeli, esneyerek değil (test_two_trimmed_circles_move_together). Süpürme
    // koşulsuz açılırsa o yayın 5 bilinmeyenine karşı 4 denklem kalır, en-küçük-kareler
    // farkı süpürmeye de yayar ve yay ötelenmek yerine DEFORME olur (ölçüldü).
    //
    // NEDEN YİNE DE GEREKLİ: iki ucu da bağlı bir yayda donuk süpürme YAZILMAMIŞ bir
    // denklemdir; sistemi AŞIRI KISITLI yapabilir ve o zaman çözüm YOKTUR (bkz.
    // kConstraintInconsistentRatio'daki ölçüm). `recalculateAll` bu yüzden önce donuk
    // modeli dener, YALNIZCA sonuç tutarsız çıkarsa süpürmeleri serbest bırakarak
    // TEKRAR dener ve iyi olanı tutar. Yani bu bayrak bir GERİ DÜŞÜŞTÜR, varsayılan
    // model değil — kararı sezgi değil ÖLÇÜM verir.
    //
    // Süpürme, iki ucu da SERT konumlandırılmış (çakışıklık / NoktaŞekilÜzerinde /
    // SabitNokta / mesafe ölçüsü) yaylarda açılır; öteki yaylarda bayrak açıkken bile
    // donuk kalır (serbest uçlu bir yayın süpürmesini oynatmak, başka yerdeki bir
    // çelişkiyi o yayı büzerek "çözmüş" gibi gösterirdi).
    static double solveConstraints(ShapeBox* box, Shape* anchor,
                                   Shape* fixedShape, bool wholeShapeFixed, ShapeType fixedPart,
                                   ConstraintSystem& sys, bool dragging = false,
                                   const std::vector<std::pair<Shape*, Shape*>>* extraCirclePairGauge = nullptr,
                                   bool freeArcSweeps = false);

    static void commitConstraintSystem(const ConstraintSystem& sys);

    // `outConsistent` (isteğe bağlı): kabul edilen sonuç kısıtlamaları GERÇEKTEN sağlıyor
    // mu (artık ≤ kConstraintInconsistentRatio × alt-graf açıklığı)? Kabul eşiği MUTLAK
    // 1.0 olduğu için "kabul edildi" ≠ "sağlandı". Bir şekli DONDURARAK deneyen ve
    // olmazsa donmasız tekrar deneyen çağıranlar (Teğet, çift kısıtlamalar) bunu sorar:
    // donuk denemenin çözümsüz ama eşiğin altında kalan sonucu "başarı" sayılmamalı
    // (2026-11-06, bağlantı kolu — bkz. test_tangent_near_miss_on_fully_constrained_boss).
    // solveAndCommitOrReject + "kabul = sağlandı": tutarsız sonuç geri alınır ve conflictMsg bildirilir.
    // Tek adımlı kısıt eklemeleri için (bkz. tanımdaki gerekçe, 2026-11-25).
    static bool solveConsistentOrReject(ShapeBox* box, Shape* anchor, Shape* fixedShape, bool wholeShapeFixed,
                                        ShapeType fixedPart, const std::string& conflictMsg);
    static bool solveAndCommitOrReject(ShapeBox* box, Shape* anchor,
                                       Shape* fixedShape, bool wholeShapeFixed, ShapeType fixedPart,
                                       const std::string& conflictMsg,
                                       const std::vector<std::pair<Shape*, Shape*>>* extraCirclePairGauge = nullptr,
                                       bool* outConsistent = nullptr);
    // Kapsam süresince LM Jacobian'ı MERKEZİ fark (varsayılan ileri fark). Yalnız bir işlemin son ret kararından sonra,
    // işlemin bütün deneme dizisini bir kez daha koşturmak için (gerekçe: ConstraintSolver.cpp, sCentralJacobianDepth).
    static int sCentralJacobianDepth;
    struct CentralJacobianScope {
        CentralJacobianScope() { ++sCentralJacobianDepth; }
        ~CentralJacobianScope() { --sCentralJacobianDepth; }
    };

    // Bir ÖLÇÜ (uzunluk / yarıçap / mesafe / açı) EKLENDİKTEN ya da DEĞİŞTİRİLDİKTEN
    // sonra çağrılır: sahnenin TAMAMINI kendi doğal yakınsamasına götürür ve kalan
    // artık gerçek bir çözümsüzlüğe işaret ediyorsa kullanıcıya bildirir.
    //
    // NEDEN AYRI BİR ADIM (kullanıcı isteği 2026-09-04): `solveAndCommitOrReject`
    // yalnızca ölçünün DOKUNDUĞU alt-grafı çözer. Kullanıcı ise tam kısıtlı bir parçada
    // bir ölçüyü değiştirdiğinde "her şeyin yeniden hesaplanmasını" bekliyor — hem
    // komşu bileşenler hem de TAM KISITLI bayrakları (renk göstergesi) için.
    //
    // NEDEN `solveAndCommitOrReject`'İN İÇİNDE DEĞİL: o fonksiyon her KISITLAMA ekleme
    // yolunun ortak geçidi; Pah/Kavis/Dizi gibi araçlar onu tek bir kullanıcı eyleminde
    // ONLARCA kez çağırıyor. Sahnenin tamamını orada yeniden çözmek maliyeti O(n²)
    // yapardı (bkz. CONTEXT.md "Sparse Jacobian" perf notları). Ölçü değişimi ise
    // tanımı gereği TEK bir kullanıcı eylemidir.
    static void settleAfterDimensionChange(ShapeBox* box);

    // YAN ETKİSİZ ölçüm: anchor'ın alt-grafı ŞU ANKİ geometriyle kısıtlarını tutarlı
    // sağlıyor mu (artık ≤ kConstraintInconsistentRatio × açıklık)? Çözüm commit EDİLMEZ.
    // recalculateAll'un iki modeli (donuk / serbest süpürme) de denenir; biri yeterse evet.
    static bool isSubgraphConsistent(ShapeBox* box, Shape* anchor);

    // İŞLEM ÖNCESİ ölçekle tutarlılık — DimensionEditGuard::settleOrRestore ile AYNI ölçüt (kaçak, açıklığı
    // şişirip kendi sınırını gevşetemez). Ölçek işlemden ÖNCE subgraphScale ile alınır. Şekil silen/yaratan araçlar
    // (Yuvarlat, Pah) guard'ı kullanamaz; bunu ShapeBox::runCornerToolGuarded kullanır (2026-11-26).
    struct ConsistencyScale { double span = 0.0, maxAbs = 1.0; };
    static ConsistencyScale subgraphScale(ShapeBox* box, Shape* anchor);
    static bool isSubgraphConsistentAtScale(ShapeBox* box, Shape* anchor, const ConsistencyScale& pre);
    // YAN ETKİSİZ: alt-grafın ŞU ANKİ artığı / açıklığı (iki süpürme modelinin iyisi). Plato ölçümü (2026-11-27).
    static double subgraphResidualRatio(ShapeBox* box, Shape* anchor);
    // Çizgi–yay eklemlerinin tarafını şimdi kaydet (ShapeBox::pushState; recalculateAll ile aynı kural).
    static void recordJointSides(ShapeBox* box);
    // Kabul edilen sürükleme karesi: `dragged`ın bileşenindeki eklemlerin tarafı YENİDEN yazılır. Parmakla teğet konumun ötesine
    // geçirilen köşe, kayıt eski tarafta kaldığı için çizim açılınca geri sıçrıyordu (ölçüldü: 2.76 birim, 2026-12-20).
    static void recordJointSidesAfterDrag(ShapeBox* box, Shape* dragged);

    // K1 (2026-11-28): uzak hedefe bağlamadan ÖNCE uç (s, part) goal()'e (her karede yeniden sorulur) götürülür: alt-graf
    // serbestse (sabitleyicisi yok, `frozen`ı içermiyor) rijit öteleme, değilse sürükleme kareleri. Kısıt eklenmeden
    // çağrılmalı; yalnız başlangıç tahmini — ret yolu geri yüklemeyi çağırana ait.
    static constexpr double kApproachStepRatio = 0.1;   // kare adımı = 0.1 × alt-graf açıklığı; daha kısa sıçramada çalışmaz
    static constexpr int kApproachMaxFrames = 200;
    static void approachByDrag(ShapeBox* box, Shape* s, ShapeType part, Shape* frozen,
                               const std::function<bool(double&, double&)>& goal);

    // ÖLÇÜ ekleme/düzenlemenin tutarlılık kapısı (2026-11-07, L braket). Ölçü yolları
    // `solveAndCommitOrReject` (MUTLAK 1.0 eşiği) + `settleAfterDimensionChange`
    // (recalculateAll: "geri sarılmaz, uyarır" — o karar "Yeniden Hesapla" menü komutu
    // içindi) ile bitiyordu. Sonuç: imkânsız bir ölçü düzenlemesi (eş merkezli R4/R12
    // köşe yaylı braketin et kalınlığını 8 → 10) KABUL ediliyor, tam kısıtlı profil
    // bozuluyordu (yatay kenar 0.29 eğildi, yaylar eş merkezliliği kaybetti) ve her şey
    // YEŞİL görünüyordu — yalnızca bir uyarı çıkıyordu. Kısıt ekleme yollarının ilkesi
    // ("çelişkiliyse HİÇ commit etme, geri al, uyar") ölçülere de uygulanır.
    //
    // Kullanım: ölçü yolunun BAŞINDA kur (geometri/kısıt değişmeden), sonunda
    // settleOrRestore ile bitir. İşlemden ÖNCE de tutarsız olan bir alt-graf (ör. eski
    // bir dosyanın birikmiş çelişkisi) kapıdan muaftır — o durumda eski davranış
    // (en iyi hâl + uyarı) sürer, aksi halde o parçada HİÇBİR ölçü düzenlenemezdi.
    class DimensionEditGuard {
    public:
        DimensionEditGuard(ShapeBox* box, Shape* a, Shape* b = nullptr);
        // settleAfterDimensionChange + kapı. false: geometri işlem öncesine döndü,
        // kısıtlar `savedConstraints`'e geri yüklendi, `msg` bildirildi.
        bool settleOrRestore(Shape* anchor, std::vector<GeometricConstraint>& savedConstraints,
                             const std::string& msg);
        // Koşulsuz geri dönüş: geometri işlem öncesine, kısıtlar `savedConstraints`'e; `msg` bildirilir.
        void restoreAndReport(std::vector<GeometricConstraint>& savedConstraints, const std::string& msg);
    private:
        ShapeBox* box_;
        std::vector<Shape*> sub_;
        std::vector<double> before_;
        // Çakışık grupların eklem tarafı hafızası (CoincidentGroup::rootSide): ret yolundaki recalculateAll onu
        // yazabiliyor; geometriyle birlikte geri yüklenmezse geçmişe yazılmamış değişiklik kalır (fuzz tohum 11).
        std::vector<int> rootSides_;
        void restoreRootSides();
        bool preConsistent_;
        double preSpan_ = 0.0, preMaxAbs_ = 1.0;   // işlem öncesi ölçek (kaçağa karşı)
    };

    static void enforceConstraints(ShapeBox* box, Shape* movedShape, ShapeType draggedPart = NONE);
    // Kullanıcı sürüklemesinin karesi: tam kısıtlı şekil kapısı, kare başı anlık görüntüsü, ön-çözüm yamaları,
    // sonra iki katmanlı çözücü (DragSolver::solveFrame, bkz. DragSolver.h). true: kare kabul edildi. false: kare
    // reddedildi, alt-graf kare başına döndü (çağıran sürüklenen şekli geri alır); yalnız gerçek çelişkide uyarı.
    static bool enforceConstraintsStrict(ShapeBox* box, Shape* movedShape, ShapeType draggedPart = NONE);

    // TAM KISITLI GÖSTERGESİNİ ERTELE (2026-11-26, E yavaşlık). Kapsam boyunca updateFullyConstrainedFlags yalnız
    // "kirli" işaretler; en dıştaki kapsam kapanırken BİR KEZ hesaplanır. Ölçü/açı kademeli yaklaşması her ara adımda
    // recalculateAll → gösterge çağırıyordu: ölçüldü (rastgele senaryo tohum 31 adım 26, 131 şekil / 516 bilinmeyen)
    // tek Açı işleminde 10 çağrı. Ara değerleri okuyan yok (okuyanlar: çizim, sürükleme kapısı, toplu taşıma —
    // hiçbiri ölçü işleminin İÇİNDE çalışmaz). Tek iş parçacıklı (sahne kilidi altında) kullanım.
    class FullyConstrainedFlagsDefer {
    public:
        explicit FullyConstrainedFlagsDefer(ShapeBox* box) : box_(box) { ++depth(); }
        ~FullyConstrainedFlagsDefer();
        FullyConstrainedFlagsDefer(const FullyConstrainedFlagsDefer&) = delete;
        FullyConstrainedFlagsDefer& operator=(const FullyConstrainedFlagsDefer&) = delete;
        static int& depth() { static int d = 0; return d; }
        static bool& dirty() { static bool f = false; return f; }
    private:
        ShapeBox* box_;
    };

    // Her şeklin Shape::isFullyConstrained bayrağını günceller: bağlı bileşen başına
    // (collectSubgraph), hiçbir kanal donmadan (fixedShape=nullptr) kurulan Jacobian'ın
    // rank'i bilinmeyen sayısına eşitse o bileşendeki TÜM şekiller tam kısıtlı sayılır.
    // pushState/undo/redo'dan sonra çağrılır (bkz. ShapeBox.cpp) — çizim UZUN sürmesin
    // diye her framede DEĞİL, yalnızca kısıtlama/şekil kümesi değiştiğinde koşar.
    static void updateFullyConstrainedFlags(ShapeBox* box);

    // Sahnedeki TÜM bağlı bileşenleri, her biri kendi doğal yakınsamasına gelene kadar
    // yeniden çözer ("Yeniden Hesapla" menü komutu, kullanıcı isteği 2026-09-01).
    // Kısıtlama EKLEMEZ/KALDIRMAZ ve hiçbir isteği REDDETMEZ — yalnızca mevcut
    // kısıtlamaların artığını sıfıra yaklaştırır. Sürükleme sırasında her kare TEK bir
    // LM çağrısı koştuğu için büyük bileşenlerde küçük artıklar birikebiliyor; bu komut
    // onları tek seferde temizler. Sonunda `updateFullyConstrainedFlags` de koşar ki
    // renk göstergesi güncel olsun. Toplam artık normunu döner (0'a ne kadar yakınsa
    // eskiz o kadar temiz).
    static double recalculateAll(ShapeBox* box);
};

#endif // SIMPLE_SKETCH_CONSTRAINTSOLVER_H
