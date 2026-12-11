package com.ms.simplesketch

import android.annotation.SuppressLint
import android.graphics.drawable.GradientDrawable
import android.os.Handler
import android.os.Looper
import android.util.TypedValue
import android.view.Gravity
import android.view.MotionEvent
import android.view.View
import android.view.ViewGroup
import android.widget.ImageButton
import android.widget.PopupWindow
import android.widget.TextView
import androidx.core.content.ContextCompat

/**
 * Alt bar ve araç panellerindeki ikonların kısa açıklamaları — ikona UZUN BASINCA
 * ikonun hemen üstünde küçük bir baloncukta gösterilir (kullanıcı isteği 2026-10-08:
 * yeni ya da unutmuş bir kullanıcı ikonun ne işe yaradığını öğrenebilsin). Uzun basma
 * tıklamayı TETİKLEMEZ: yalnızca açıklamayı gösterir, mod değişmez. Baloncuk parmak
 * basılıyken durur, bırakınca [HIDE_AFTER_RELEASE_MS] sonra kaybolur.
 *
 * Neden toast değil: toast ekranın altında alt barın üstüne binip ikonları örtüyordu ve
 * Android 12+ onu iki satırda kesiyor (kullanıcı ikisini karşılaştırıp baloncuğu seçti).
 *
 * Neden Android'in KENDİ tooltip'i (setTooltipText) değil: emülatörde (Android 15)
 * çalıştı ama kullanıcının telefonunda (Samsung, Android 17) hiç çıkmadı — ölçüldü:
 * uzun basma algılanmıyor, parmak kalkınca normal TIKLAMA çalışıyordu. Uzun basmayı
 * kendimiz yakalıyoruz (toast sürümünde o telefonda çalışan yol) ve baloncuğu kendimiz
 * çiziyoruz; böylece her sürümde aynı davranır.
 *
 * Anahtar ikonun `contentDescription`'ı. Yeni bir ikon eklerken buraya da bir satır
 * ekle; eksikse yalnızca ikonun adı gösterilir. Metinler kısa (~70 karakter): baloncuk
 * bir bakışta okunmalı.
 */
object IconHelp {

    private val texts = mapOf(
        // Alt bar
        "Menü" to "Menü: kaydet, aç, geri al, yeniden hesapla ve diğer komutlar",
        "Çiz" to "Çiz: nokta, çizgi, yay, daire gibi şekil çizme araçları",
        "Düzenleme Araçları" to "Düzenleme: kırp, uzat, yuvarlat, aynala, döndür gibi araçlar",
        "Kısıtlamalar" to "Kısıtlamalar: yatay, dikey, teğet gibi geometrik ilişkiler",
        "Boyutsal Kısıtlamalar" to "Ölçüler: uzunluk, mesafe, yarıçap ve açı ölçüsü verir",
        "Kısıtlama Listesi" to "Kısıtlama Listesi: tüm kısıtlamaları gör, gizle ya da sil",

        // Çizim
        "Nokta" to "Nokta: dokunduğun yere bağımsız bir nokta koyar",
        "Çizgi" to "Çizgi: başlangıçtan bitişe sürükleyerek düz çizgi çizer",
        "Yay" to "Yay: sırayla merkeze, başlangıca ve bitişe dokun",
        "Halka" to "Daire: merkezden dışa sürükleyerek çizer",
        "Dikdörtgen" to "Dikdörtgen: köşeden karşı köşeye sürükleyerek çizer",
        "Polyline" to "Çoklu çizgi: her sürükleme bağlı bir parça ekler, dokununca biter",
        "Çokgen" to "Çokgen: önce kenar sayısını gir, sonra merkezden sürükle",
        "Elips" to "Elips: köşeden köşeye sürüklenen kutunun içine çizilir",

        // Düzenleme
        "Kırp" to "Kırp: kesişimler arasındaki parçaya dokun, o parça silinir",
        "Uzat" to "Uzat: şeklin ucuna dokun, ilk karşılaştığı şekle kadar uzar",
        "Yuvarlat" to "Yuvarlat: iki şekle dokun, yarıçapı gir; köşe yayla yuvarlanır",
        "Pah" to "Pah: iki çizgiye dokun, mesafeyi gir; köşe düz kesilir",
        "Öteleme" to "Öteleme: şekle dokun, mesafeyi gir; paralel kopya eklenir",
        "Aynala" to "Aynala: önce şekle, sonra eksen çizgisine dokun; ayna kopyası",
        "Dizi" to "Dizi: şekle, sonra adım yönüne dokun; adet gir, kopyalar dizilir",
        "Döndür" to "Döndür: şekle, sonra pivot noktasına dokun; açıyı gir",
        "Ölçekle" to "Ölçekle: şekle, sonra pivot noktasına dokun; katsayıyı gir",
        "Kutu Seç" to "Kutu Seç: sürükle, kutuya giren tüm şekiller seçilir",

        // Kısıtlamalar
        "Kesişim" to "Kesişim: iki şekle dokun, kesiştikleri yere nokta konur",
        "Yardımcı Göster/Gizle" to "Yardımcı geometriyi göster ya da gizle",
        "Snap" to "Snap: çizerken mevcut noktalara ve 45°'lik açılara yapışır",
        "Izgara" to "Izgara: kılavuz ızgarayı gösterir ve noktaları ona yapıştırır",
        "Ortho" to "Ortho: çizimi yatay ya da dikey doğrultuya kilitler",
        "Teğet" to "Teğet: bir çizgi ile daireye ya da iki daireye dokun",
        "Yatay" to "Yatay: dokunduğun çizgiyi yatay tutar",
        "Dikey" to "Dikey: dokunduğun çizgiyi dikey tutar",
        "Paralel" to "Paralel: iki çizgiye dokun, birbirine paralel kalırlar",
        "Çakışık" to "Çakışık: önce bir noktaya, sonra başka bir noktaya, şekle ya da eksene dokun",
        "Eş Uzunluk" to "Eş uzunluk: iki çizgiye dokun boyları, iki daire/yaya dokun yarıçapları eşit kalır",
        "Eş Yarıçap" to "Eş yarıçap: iki yay ya da daireye dokun, yarıçaplar eşit kalır",
        "Eş Merkezli" to "Eş merkezli: iki yay ya da dairenin merkezini çakıştırır",
        "Sabit Nokta" to "Sabit nokta: bir noktaya dokun, X/Y koordinatına kilitlenir",
        "Simetri" to "Simetri: iki noktaya, sonra eksene dokun; aynada takip ederler",
        "Kısıtlama Sil" to "Kısıtlama sil: ekrandaki kısıtlama simgesine dokun, kaldırılır",

        // Boyutlar
        "Mesafe" to "Mesafe: çizgiye dokun boyunu, iki noktaya dokun aralığını ölçer",
        "Yarıçap" to "Yarıçap: yay ya da daireye dokun, yarıçap ölçüsü verir",
        "Yatay Mesafe" to "Yatay mesafe: iki nokta arasındaki X farkını sabitler",
        "Dikey Mesafe" to "Dikey mesafe: iki nokta arasındaki Y farkını sabitler",
        "Açı" to "Açı: iki çizgiye, ya da çizgi ve eksene dokun; açıyı sabitler",
    )

    private const val HIDE_AFTER_RELEASE_MS = 2500L

    private val handler = Handler(Looper.getMainLooper())
    private var bubble: PopupWindow? = null
    private val hideBubble = Runnable { dismiss() }

    fun textFor(description: CharSequence?): String? =
        description?.toString()?.let { texts[it] ?: it }

    /**
     * [root] altındaki açıklaması olan TÜM ImageButton'lara uzun basma baloncuğu bağlar.
     * Panel ikonları kodla eklendiği için tüm kurulumdan SONRA çağrılmalı.
     */
    @SuppressLint("ClickableViewAccessibility")   // dokunuşu TÜKETMİYOR, yalnızca izliyor
    fun attachAll(root: View) {
        if (root is ImageButton) {
            val text = textFor(root.contentDescription) ?: return
            root.setOnLongClickListener { show(it, text); true }
            root.setOnTouchListener { _, e ->
                if (e.actionMasked == MotionEvent.ACTION_UP || e.actionMasked == MotionEvent.ACTION_CANCEL) {
                    handler.removeCallbacks(hideBubble)
                    if (bubble != null) handler.postDelayed(hideBubble, HIDE_AFTER_RELEASE_MS)
                }
                false
            }
            return
        }
        if (root is ViewGroup) for (i in 0 until root.childCount) attachAll(root.getChildAt(i))
    }

    /** Açık baloncuğu kapatır (ör. ekrandan çıkılırken). */
    fun dismiss() {
        handler.removeCallbacks(hideBubble)
        try { bubble?.dismiss() } catch (_: Exception) { }
        bubble = null
    }

    private fun show(anchor: View, text: String) {
        dismiss()
        val ctx = anchor.context
        val dm = ctx.resources.displayMetrics
        fun dp(v: Float) = TypedValue.applyDimension(TypedValue.COMPLEX_UNIT_DIP, v, dm).toInt()

        val label = TextView(ctx).apply {
            this.text = text
            setTextColor(ContextCompat.getColor(ctx, R.color.sketch_text))
            setTextSize(TypedValue.COMPLEX_UNIT_SP, 14f)
            setPadding(dp(12f), dp(8f), dp(12f), dp(8f))
            maxWidth = minOf(dp(300f), dm.widthPixels - dp(32f))
            background = GradientDrawable().apply {
                cornerRadius = dp(8f).toFloat()
                setColor(ContextCompat.getColor(ctx, R.color.sketch_surface_variant))
                setStroke(dp(1f), ContextCompat.getColor(ctx, R.color.sketch_outline))
            }
        }
        label.measure(
            View.MeasureSpec.makeMeasureSpec(dm.widthPixels, View.MeasureSpec.AT_MOST),
            View.MeasureSpec.makeMeasureSpec(0, View.MeasureSpec.UNSPECIFIED)
        )
        val w = label.measuredWidth
        val h = label.measuredHeight

        // İkonun ORTASININ üstünde; ekran kenarına taşarsa içeri itilir (kaydırılan
        // panellerde en sağdaki ikon da ekranın kenarında olabilir).
        val loc = IntArray(2)
        anchor.getLocationOnScreen(loc)
        val margin = dp(8f)
        val x = (loc[0] + anchor.width / 2 - w / 2).coerceIn(margin, maxOf(margin, dm.widthPixels - w - margin))
        val y = maxOf(margin, loc[1] - h - dp(6f))

        bubble = PopupWindow(label, w, h, /*focusable=*/false).apply {
            isTouchable = false          // altındaki dokunuşları ÇALMASIN
            showAtLocation(anchor.rootView, Gravity.NO_GRAVITY, x, y)
        }
    }
}
