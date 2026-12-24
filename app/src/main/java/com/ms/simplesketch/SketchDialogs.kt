package com.ms.simplesketch

import android.content.ActivityNotFoundException
import android.content.Context
import android.content.Intent
import android.content.res.ColorStateList
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.graphics.drawable.RippleDrawable
import android.net.Uri
import android.text.SpannableStringBuilder
import android.text.Spanned
import android.text.style.RelativeSizeSpan
import android.text.style.StyleSpan
import android.widget.Toast
import android.view.Gravity
import android.view.View
import android.widget.CheckBox
import android.widget.EditText
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.ScrollView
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

    /**
     * "Nasıl Kullanılır": açılış ekranındaki "?" ve çizim ekranının ≡ menüsü. Uzun metin yerine
     * (2026-12-16, kullanıcı kararı) rehberli alıştırmalar ([Tutorial]) ve hareket kartları ([GestureGuide]). [start] seçileni açar.
     */
    internal fun showHelp(context: Context, start: (Intent) -> Unit) {
        val builder = builder(context)
        val ctx = builder.context
        val dp = ctx.resources.displayMetrics.density
        fun px(v: Int) = (v * dp).toInt()
        val list = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL; setPadding(px(16), px(12), px(16), 0) }
        val dialog = builder.setTitle(R.string.help_title).setView(android.widget.ScrollView(ctx).apply { addView(list) })
            .setNegativeButton(R.string.action_close, null).create()
        fun option(icon: Int, title: Int, subtitle: Int, action: () -> Unit) {
            val row = LinearLayout(ctx).apply {
                gravity = Gravity.CENTER_VERTICAL
                setPadding(px(12), px(12), px(12), px(12))
                background = RippleDrawable(ColorStateList.valueOf(0x334DD0E1),
                    GradientDrawable().apply {
                        cornerRadius = 14 * dp
                        setColor(ctx.getColor(R.color.sketch_surface))
                        setStroke(px(1), ctx.getColor(R.color.sketch_outline))
                    }, null)
                setOnClickListener { dialog.dismiss(); action() }
            }
            row.addView(ImageView(ctx).apply {
                setImageResource(icon)
                setColorFilter(ctx.getColor(R.color.sketch_accent))
                setBackgroundResource(R.drawable.bg_icon_tile)
                setPadding(px(10), px(10), px(10), px(10))
            }, LinearLayout.LayoutParams(px(48), px(48)))
            val texts = LinearLayout(ctx).apply { orientation = LinearLayout.VERTICAL; setPadding(px(14), 0, 0, 0) }
            texts.addView(label(ctx, ctx.getString(title)).apply { textSize = 17f; setTypeface(typeface, Typeface.BOLD) })
            texts.addView(label(ctx, ctx.getString(subtitle), muted = true))
            row.addView(texts, LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f))
            list.addView(row, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT)
                .apply { bottomMargin = px(12) })
        }
        option(R.drawable.ic_new, R.string.welcome_help, R.string.welcome_help_sub) { start(WelcomeActivity.news(context)) }
        option(Guide.FIRST.icon, R.string.help_learn, Guide.FIRST.sub) { start(Guide.FIRST.intent(context)) }
        for (guide in Guide.entries - Guide.FIRST) option(guide.icon, guide.title, guide.sub) { start(guide.intent(context)) }
        for (group in LessonGroup.entries) option(group.icon, group.title, group.sub) { start(LessonsActivity.intent(context, group)) }
        option(R.drawable.ic_gesture, R.string.help_gestures, R.string.help_gestures_sub) { GestureGuide.show(context) }
        option(R.drawable.ic_info, R.string.about_title, R.string.about_sub) { showAbout(context) }
        dialog.show()
    }

    /** Hakkında: sürüm + geliştiriciye ulaşma (hata bildirimi dışındaki konular; hata için ≡ → Hata Bildir). */
    private fun showAbout(context: Context) {
        val builder = builder(context)
        val ctx = builder.context
        val dp = ctx.resources.displayMetrics.density
        val pad = (24 * dp).toInt()
        val mail = {
            try {
                context.startActivity(Intent(Intent.ACTION_SENDTO, Uri.parse("mailto:" + BugReport.CONTACT_EMAIL))
                    .putExtra(Intent.EXTRA_SUBJECT, ctx.getString(R.string.app_name)))
            } catch (_: ActivityNotFoundException) {
                Toast.makeText(context, R.string.about_no_mail_app, Toast.LENGTH_LONG).show()
            }
        }
        val content = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(pad, pad / 2, pad, 0)
            addView(label(ctx, ctx.getString(R.string.app_name)).apply { textSize = 20f; setTypeface(typeface, Typeface.BOLD) })
            addView(label(ctx, ctx.getString(R.string.about_version, BuildConfig.VERSION_NAME), muted = true))
            addView(label(ctx, ctx.getString(R.string.about_contact)).apply { textSize = 16f; setPadding(0, pad, 0, pad / 3) })
            // Seçilebilir: e-posta uygulaması yoksa adres kopyalanabilsin.
            addView(label(ctx, BugReport.CONTACT_EMAIL).apply {
                textSize = 16f
                setTextColor(ctx.getColor(R.color.sketch_accent))
                setTextIsSelectable(true)
            })
            addView(label(ctx, ctx.getString(R.string.about_licenses)).apply {
                textSize = 16f
                setTextColor(ctx.getColor(R.color.sketch_accent))
                gravity = Gravity.CENTER_VERTICAL
                minHeight = (56 * dp).toInt()
                background = RippleDrawable(ColorStateList.valueOf(0x334DD0E1), null, GradientDrawable().apply { setColor(-1) })
                setOnClickListener { showLicenses(context) }
            }, LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, LinearLayout.LayoutParams.WRAP_CONTENT)
                .apply { topMargin = pad / 2 })
        }
        builder.setTitle(R.string.about_title).setView(content)
            .setNegativeButton(R.string.action_close, null)
            .setPositiveButton(R.string.about_write) { _, _ -> mail() }
            .show()
    }

    /**
     * Açık kaynak lisansları: uygulamanın kendi lisansı + üçüncü taraf bildirimleri + GPL metni. Metinler depo
     * kökündeki THIRD_PARTY_NOTICES.md ve LICENSE'tan derlemede assets/licenses'a kopyalanır (app/build.gradle.kts).
     */
    private fun showLicenses(context: Context) {
        val builder = builder(context)
        val ctx = builder.context
        val pad = (24 * ctx.resources.displayMetrics.density).toInt()
        fun asset(name: String) = ctx.assets.open("licenses/$name").bufferedReader().use { it.readText() }
        // `kod` işaretleri yalnız bildirim dosyasında atılır; GPL metnindeki tırnaklar aynen kalmalı.
        val notices = asset("THIRD_PARTY_NOTICES.md").replace(Regex("`([^`\n]+)`"), "$1")
        val content = LinearLayout(ctx).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(pad, 0, pad, pad / 2)
            addView(label(ctx, ctx.getString(R.string.about_licenses_intro)))
            addView(label(ctx, SOURCE_URL).apply {
                setTextColor(ctx.getColor(R.color.sketch_accent))
                setTextIsSelectable(true)
            })
            addView(label(ctx, licenseText(notices)).apply { textSize = 12f; setPadding(0, pad, 0, pad) })
            addView(label(ctx, licenseText("## GNU General Public License v3.0\n\n" + asset("LICENSE"))).apply { textSize = 12f })
        }
        builder.setTitle(R.string.about_licenses)
            .setView(ScrollView(ctx).apply { setPadding(0, pad / 2, 0, 0); addView(content) })
            .setNegativeButton(R.string.action_close, null)
            .show()
    }

    /** 80 sütuna kırılmış metni telefona uyarlar: paragraf satırları birleşir, "#" başlıkları kalın olur, ``` atılır. */
    private fun licenseText(raw: String): CharSequence {
        val out = SpannableStringBuilder()
        var joinable = false // önceki satır bir paragrafın içinde mi
        for (line in raw.lineSequence()) {
            val text = line.trim()
            when {
                text.isEmpty() || text.startsWith("```") -> {
                    if (joinable) out.append("\n\n")
                    joinable = false
                }
                text.startsWith("#") -> {
                    val start = out.length
                    out.append(text.trimStart('#', ' '))
                    out.setSpan(StyleSpan(Typeface.BOLD), start, out.length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                    out.setSpan(RelativeSizeSpan(1.25f), start, out.length, Spanned.SPAN_EXCLUSIVE_EXCLUSIVE)
                    out.append("\n\n")
                    joinable = false
                }
                else -> {
                    if (joinable) out.append(if (text.startsWith("- ")) "\n" else " ")
                    out.append(text)
                    joinable = true
                }
            }
        }
        return out
    }

    private const val SOURCE_URL = "https://github.com/sumercan/SimpleSketch"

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
