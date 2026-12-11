package com.ms.simplesketch

import android.content.Context
import android.content.res.ColorStateList
import android.view.View
import android.widget.CheckBox
import android.widget.EditText
import androidx.appcompat.widget.PopupMenu
import android.widget.TextView
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.view.ContextThemeWrapper
import com.google.android.material.dialog.MaterialAlertDialogBuilder

/**
 * UYGULAMANIN TEK DİYALOG / AÇILIR MENÜ STİLİ (2026-12-01): koyu "blueprint" (sketch_surface_variant yüzey, sketch_text
 * yazı, sketch_accent düğme, 18dp köşe), gece/gündüz modundan BAĞIMSIZ, hangi etkinlikten açılırsa açılsın.
 *
 * Neden açık overlay + açık renkler: çizim ekranının teması DayNight (gündüzde AÇIK). Diyalog overlay'i
 * (Theme.SimpleSketch.Dialog) yüzeyi koyulaştırır ama etkinlik bağlamıyla kurulan görünümler açık temanın
 * renklerini alıyordu (Hata Bildir'de emülatörde görüldü: koyu yüzeyde soluk yazı). Bu yüzden:
 *  - [builder] overlay'i AÇIKÇA verir (etkinliğin materialAlertDialogTheme'ine güvenmez),
 *  - özel görünümler [builder]'ın `context`'iyle kurulur ve [label] / [styleEditText] / [styleCheckBox] renkleri
 *    paletten açıkça verir. Yalnız GÖRÜNÜM: giriş türü, odak, klavye, doğrulama çağıranda kalır.
 */
object SketchDialogs {
    fun builder(context: Context): MaterialAlertDialogBuilder =
        MaterialAlertDialogBuilder(context, R.style.Theme_SimpleSketch_Dialog)

    /** ≡ / ⋮ menüleri: koyu zemin + açık yazı (açılış ekranının PopupMenu stiliyle aynı). */
    fun popupMenu(context: Context, anchor: View): PopupMenu =
        PopupMenu(ContextThemeWrapper(context, R.style.Theme_SimpleSketch_Picker), anchor)

    fun label(ctx: Context, text: CharSequence, muted: Boolean = false): TextView = TextView(ctx).apply {
        this.text = text
        setTextColor(ctx.getColor(if (muted) R.color.sketch_text_muted else R.color.sketch_text))
        textSize = 14f
    }

    /** Yazı, ipucu ve alt çizgi (odakta vurgu rengi, değilken soluk) — imleç rengi overlay'in colorControlActivated'ı. */
    fun styleEditText(e: EditText): EditText = e.apply {
        // Devre dışı alan (ör. Döndür'de "Tam tur" işaretliyken açı) soluk görünsün.
        setTextColor(ColorStateList(arrayOf(intArrayOf(-android.R.attr.state_enabled), intArrayOf()),
            intArrayOf(context.getColor(R.color.sketch_text_muted), context.getColor(R.color.sketch_text))))
        setHintTextColor(context.getColor(R.color.sketch_text_muted))
        backgroundTintList = ColorStateList(
            arrayOf(intArrayOf(android.R.attr.state_focused), intArrayOf(-android.R.attr.state_enabled), intArrayOf()),
            intArrayOf(context.getColor(R.color.sketch_accent), context.getColor(R.color.sketch_outline),
                       context.getColor(R.color.sketch_text_muted)))
    }

    fun styleCheckBox(c: CheckBox): CheckBox = c.apply {
        setTextColor(context.getColor(R.color.sketch_text))
        buttonTintList = ColorStateList(
            arrayOf(intArrayOf(android.R.attr.state_checked), intArrayOf()),
            intArrayOf(context.getColor(R.color.sketch_accent), context.getColor(R.color.sketch_text_muted)))
    }

    /** Tehlikeli eylem düğmesi (Sil / Sil ve Temizle): gösterildikten SONRA çağrılır. */
    fun markDanger(dialog: AlertDialog, which: Int) {
        dialog.getButton(which)?.setTextColor(dialog.context.getColor(R.color.sketch_danger))
    }
}
