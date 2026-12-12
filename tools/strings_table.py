#!/usr/bin/env python3
# Arayüz metinlerinin TEK kaynağı: her satır (anahtar, İngilizce, Türkçe).
# Üretir: app/src/main/res/values/strings.xml (İngilizce, varsayılan) ve
#         app/src/main/res/values-tr/strings.xml (Türkçe).
# Yeni metin eklerken buraya yaz ve çalıştır: python3 tools/strings_table.py
# (Çekirdek/C++ metinleri burada DEĞİL: onlar kodda TR("…", "…") ile, bkz. cpp/utils/Lang.h.)
import os

S = [
    # ── Uygulama / açılış ekranı ──
    ("app_name", "Simple Sketch", "Simple Sketch"),
    ("app_tagline", "2D CAD · Technical Drawing", "2D CAD · Teknik Çizim"),
    ("new_drawing", "New Drawing", "Yeni Çizim"),
    ("open_from_storage", "Open File", "Dosyadan Aç"),
    ("saved_projects", "SAVED PROJECTS", "KAYDEDİLEN PROJELER"),
    ("empty_title", "No saved projects yet", "Henüz kayıtlı proje yok"),
    ("empty_hint", "Start with \"New Drawing\"; files you save will be listed here.",
     "\"Yeni Çizim\" ile başlayın; kaydettiğiniz dosyalar burada listelenir."),
    ("help_title", "How to Use", "Nasıl Kullanılır"),
    ("help_ok", "Got it", "Anladım"),
    ("language", "Language", "Dil"),
    ("language_system", "System default", "Sistem dili"),
    ("language_english", "English", "English"),
    ("language_turkish", "Türkçe", "Türkçe"),
    ("project_options", "Project options", "Proje seçenekleri"),
    ("action_rename", "Rename", "Yeniden Adlandır"),
    ("action_remove_from_list", "Remove from List", "Listeden Kaldır"),
    ("action_delete", "Delete", "Sil"),
    ("action_cancel", "Cancel", "İptal"),
    ("action_save", "Save", "Kaydet"),
    ("action_ok", "OK", "Tamam"),
    ("action_apply", "Apply", "Uygula"),
    ("action_yes", "Yes", "Evet"),
    ("action_no", "No", "Hayır"),
    ("action_send", "Send", "Gönder"),
    ("rename_title", "Rename", "Yeniden Adlandır"),
    ("rename_hint", "Project name", "Proje adı"),
    ("rename_empty", "Name cannot be empty.", "Ad boş olamaz."),
    ("rename_ok", "Renamed", "Yeniden adlandırıldı"),
    ("rename_access_lost", "Renamed, but access to the file was lost. Add it again with \"Open File\".",
     "Yeniden adlandırıldı, ancak dosyaya erişim izni kayboldu. \"Dosyadan Aç\" ile yeniden ekleyin."),
    ("rename_failed", "Could not rename (the file provider may not support it).",
     "Yeniden adlandırılamadı (dosya sağlayıcı desteklemiyor olabilir)."),
    ("folder_access_title", "Folder access needed", "Klasör izni gerekiyor"),
    ("folder_access_message",
     "To rename a file, Android asks for access to the folder that contains it. Once you grant it, you can rename projects in that folder directly.",
     "Android, bir dosyayı yeniden adlandırmak için dosyanın bulunduğu klasöre erişim ister. İzni bir kez verdiğinizde o klasördeki projeleri doğrudan yeniden adlandırabilirsiniz."),
    ("folder_access_grant", "Choose Folder", "Klasörü Seç"),
    ("folder_access_wrong", "The selected folder does not contain this project. Please choose the folder the project is in.",
     "Seçilen klasör bu projeyi içermiyor. Lütfen projenin bulunduğu klasörü seçin."),
    ("delete_title", "Delete project?", "Projeyi sil?"),
    ("delete_message", "'%1$s' will be permanently deleted from the device. This cannot be undone.",
     "'%1$s' cihazdan kalıcı olarak silinecek. Bu işlem geri alınamaz."),
    ("not_a_project_title", "Not a project file", "Proje dosyası değil"),
    ("not_a_project_message", "'%1$s' is not a project file (.json), so it will not be deleted from the device. Remove it from the list?",
     "'%1$s' bir proje dosyası (.json) değil, bu yüzden cihazdan silinmeyecek. Listeden kaldırılsın mı?"),
    ("delete_ok", "Deleted", "Silindi"),
    ("delete_failed", "Could not delete the file.", "Dosya silinemedi."),
    ("removed_from_list", "Removed from list", "Listeden kaldırıldı"),
    ("file_missing", "File not found", "Dosya bulunamadı"),
    ("file_missing_open", "This file is no longer accessible. Remove it from the list?",
     "Bu dosya artık erişilebilir değil. Listeden kaldırılsın mı?"),
    ("draft_title", "Unsaved drawing", "Kaydedilmemiş çizim"),
    ("draft_meta", "Last change · %1$s", "Son değişiklik · %1$s"),
    ("draft_options", "Unsaved drawing options", "Kaydedilmemiş çizim seçenekleri"),
    ("draft_pending_title", "You have an unsaved drawing", "Kaydedilmemiş çizim var"),
    ("draft_pending_message", "You have a drawing you have not saved. If you start a new drawing, it will be deleted.",
     "Kaydetmediğiniz bir çiziminiz var. Yeni çizime başlarsanız o çizim silinir."),
    ("draft_pending_clear_message", "You have a drawing you have not saved. If you clear and start a new drawing, it will be deleted.",
     "Kaydetmediğiniz bir çiziminiz var. Temizleyip yeni çizime başlarsanız o çizim silinir."),
    ("draft_continue", "Continue", "Devam Et"),
    ("draft_discard_and_new", "Delete and Start New", "Sil ve Yeni Başla"),
    ("draft_discard_and_clear", "Delete and Clear", "Sil ve Temizle"),
    ("draft_delete_title", "Delete the unsaved drawing?", "Kaydedilmemiş çizim silinsin mi?"),
    ("draft_delete_message", "This drawing was never saved to a file; once deleted it cannot be recovered.",
     "Bu çizim hiçbir dosyaya kaydedilmedi; silinirse geri getirilemez."),
    ("draft_deleted", "Unsaved drawing deleted", "Kaydedilmemiş çizim silindi"),
    ("help_message",
     "SimpleSketch is a 2D CAD drawing app.\n\n"
     "THIS SCREEN\n"
     "• \"New Drawing\" opens a blank canvas; \"Open File\" adds a .json project from the device.\n"
     "• A drawing you leave without saving is not lost: it waits at the top of the list as the "
     "\"Unsaved drawing\" card. Tap it to continue where you left off; turn it into a file with ☰ → Save.\n"
     "• Tap a saved project to open it. The ⋮ on the right of the card (or a long press on the card) "
     "shows rename, remove from list and delete.\n\n"
     "DRAWING SCREEN\n"
     "• Drawing: pick a shape from the bottom bar and tap/drag on the screen to draw.\n"
     "• Selection: tap a shape and drag to move it; dragging on empty space pans the view. "
     "Pinch with two fingers to zoom.\n"
     "• Constraints: add relations such as horizontal/vertical/parallel/tangent between shapes, "
     "and dimensions such as length/radius/angle from the Dimensions panel.\n"
     "• Snap/Grid/Ortho: Snap sticks to existing points and 45° angles, Grid shows a guide and "
     "snaps to it, Ortho locks drawing to horizontal/vertical.\n"
     "• Menu (☰): save, undo, \"Recalculate\" and zoom-to-fit are here. A saved project is "
     "zoomed to fit automatically when opened.",
     "SimpleSketch bir 2D CAD çizim uygulamasıdır.\n\n"
     "BU EKRAN\n"
     "• \"Yeni Çizim\" boş bir tuval açar, \"Dosyadan Aç\" cihazdaki bir .json projesini ekler.\n"
     "• Kaydetmeden çıktığınız çizim kaybolmaz: listenin üstünde \"Kaydedilmemiş çizim\" kartı "
     "olarak bekler. Dokunarak kaldığınız yerden devam eder, ☰ → Kaydet ile dosyaya dönüştürürsünüz.\n"
     "• Kayıtlı bir projeye dokunarak açarsınız. Kartın sağındaki ⋮ (ya da karta uzun basmak) "
     "yeniden adlandırma, listeden kaldırma ve silme seçeneklerini gösterir.\n\n"
     "ÇİZİM EKRANI\n"
     "• Çizim: alt menüden bir şekil seçip ekrana dokunarak/sürükleyerek çizersiniz.\n"
     "• Seçim: bir şekle dokunup sürükleyerek taşırsınız; boş alana dokunup sürüklemek görünümü "
     "kaydırır. İki parmakla yakınlaştırıp uzaklaştırabilirsiniz.\n"
     "• Kısıtlamalar: iki şekil arasına yatay/dikey/paralel/teğet gibi ilişkiler, Boyutlar "
     "panelinden de uzunluk/yarıçap/açı gibi ölçüler verebilirsiniz.\n"
     "• Snap/Izgara/Ortho: Snap mevcut noktalara ve 45°'lik açılara yapışır, Izgara bir kılavuz "
     "gösterip ona yapıştırır, Ortho çizimi yatay/dikeye kilitler.\n"
     "• Menü (☰): kaydetme, geri alma, \"Yeniden Hesapla\" ve çizimi ekrana sığdırma komutları "
     "burada. Kayıtlı bir proje açılırken çizim zaten kendiliğinden ekrana sığdırılır."),

    # ── Çizim ekranı: alt bar ve paneller ──
    ("desc_menu", "Menu", "Menü"),
    ("desc_draw", "Draw", "Çiz"),
    ("panel_draw", "Drawing", "Çizim"),
    ("panel_edit", "Edit Tools", "Düzenleme Araçları"),
    ("panel_constraints", "Constraints", "Kısıtlamalar"),
    ("panel_dimensions", "Dimensional Constraints", "Boyutsal Kısıtlamalar"),
    ("constraint_list_title", "Constraint List", "Kısıtlama Listesi"),
    ("constraint_list_empty", "No constraints yet", "Henüz kısıtlama yok"),
    ("show_hide", "Show/Hide", "Göster/Gizle"),
    ("show_hide_all", "Show/Hide All", "Tümünü Göster/Gizle"),

    # Şekiller
    ("shape_point", "Point", "Nokta"),
    ("shape_line", "Line", "Çizgi"),
    ("shape_arc", "Arc", "Yay"),
    ("shape_circle", "Circle", "Halka"),
    ("shape_rectangle", "Rectangle", "Dikdörtgen"),
    ("shape_polyline", "Polyline", "Polyline"),
    ("shape_polygon", "Polygon", "Çokgen"),
    ("shape_ellipse", "Ellipse", "Elips"),

    # Düzenleme araçları
    ("tool_trim", "Trim", "Kırp"),
    ("tool_extend", "Extend", "Uzat"),
    ("tool_fillet", "Fillet", "Yuvarlat"),
    ("tool_chamfer", "Chamfer", "Pah"),
    ("tool_offset", "Offset", "Öteleme"),
    ("tool_mirror", "Mirror", "Aynala"),
    ("tool_array", "Array", "Dizi"),
    ("tool_rotate", "Rotate", "Döndür"),
    ("tool_scale", "Scale", "Ölçekle"),
    ("tool_box_select", "Box Select", "Kutu Seç"),

    # Kısıt araçları ve anahtarlar
    ("tool_coincident", "Coincident", "Çakışık"),
    ("tool_intersection", "Intersection", "Kesişim"),
    ("tool_tangent", "Tangent", "Teğet"),
    ("tool_horizontal", "Horizontal", "Yatay"),
    ("tool_vertical", "Vertical", "Dikey"),
    ("tool_parallel", "Parallel", "Paralel"),
    ("tool_equal_length", "Equal Length", "Eş Uzunluk"),
    ("tool_symmetric", "Symmetric", "Simetri"),
    ("tool_fixed_point", "Fixed Point", "Sabit Nokta"),
    ("tool_delete_constraint", "Delete Constraint", "Kısıtlama Sil"),
    ("tool_show_construction", "Show/Hide Construction", "Yardımcı Göster/Gizle"),
    ("tool_snap", "Snap", "Snap"),
    ("tool_grid", "Grid", "Izgara"),
    ("tool_ortho", "Ortho", "Ortho"),

    # Ölçü araçları
    ("tool_distance", "Distance", "Mesafe"),
    ("tool_radius", "Radius", "Yarıçap"),
    ("tool_distance_h", "Horizontal Distance", "Yatay Mesafe"),
    ("tool_distance_v", "Vertical Distance", "Dikey Mesafe"),
    ("tool_angle", "Angle", "Açı"),

    # Uzun basma baloncukları (IconHelp)
    ("help_menu", "Menu: save, open, undo, recalculate and other commands", "Menü: kaydet, aç, geri al, yeniden hesapla ve diğer komutlar"),
    ("help_draw", "Draw: tools for drawing points, lines, arcs, circles and more", "Çiz: nokta, çizgi, yay, daire gibi şekil çizme araçları"),
    ("help_edit", "Edit: trim, extend, fillet, mirror, rotate and more", "Düzenleme: kırp, uzat, yuvarlat, aynala, döndür gibi araçlar"),
    ("help_constraints", "Constraints: geometric relations such as horizontal, vertical, tangent", "Kısıtlamalar: yatay, dikey, teğet gibi geometrik ilişkiler"),
    ("help_dimensions", "Dimensions: set length, distance, radius and angle", "Ölçüler: uzunluk, mesafe, yarıçap ve açı ölçüsü verir"),
    ("help_constraint_list", "Constraint List: see, hide or delete all constraints", "Kısıtlama Listesi: tüm kısıtlamaları gör, gizle ya da sil"),
    ("help_point", "Point: places a free point where you tap", "Nokta: dokunduğun yere bağımsız bir nokta koyar"),
    ("help_line", "Line: drag from start to end to draw a straight line", "Çizgi: başlangıçtan bitişe sürükleyerek düz çizgi çizer"),
    ("help_arc", "Arc: tap the center, then the start, then the end", "Yay: sırayla merkeze, başlangıca ve bitişe dokun"),
    ("help_circle", "Circle: drag outward from the center", "Daire: merkezden dışa sürükleyerek çizer"),
    ("help_rectangle", "Rectangle: drag from one corner to the opposite corner", "Dikdörtgen: köşeden karşı köşeye sürükleyerek çizer"),
    ("help_polyline", "Polyline: each drag adds a connected segment; tap to finish", "Çoklu çizgi: her sürükleme bağlı bir parça ekler, dokununca biter"),
    ("help_polygon", "Polygon: enter the number of sides first, then drag from the center", "Çokgen: önce kenar sayısını gir, sonra merkezden sürükle"),
    ("help_ellipse", "Ellipse: drawn inside the box you drag corner to corner", "Elips: köşeden köşeye sürüklenen kutunun içine çizilir"),
    ("help_trim", "Trim: tap a segment between intersections to delete it", "Kırp: kesişimler arasındaki parçaya dokun, o parça silinir"),
    ("help_extend", "Extend: tap near a shape's end; it extends to the first shape it meets", "Uzat: şeklin ucuna dokun, ilk karşılaştığı şekle kadar uzar"),
    ("help_fillet", "Fillet: tap two shapes, enter the radius; the corner is rounded", "Yuvarlat: iki şekle dokun, yarıçapı gir; köşe yayla yuvarlanır"),
    ("help_chamfer", "Chamfer: tap two lines, enter the distance; the corner is cut straight", "Pah: iki çizgiye dokun, mesafeyi gir; köşe düz kesilir"),
    ("help_offset", "Offset: tap a shape, enter the distance; a parallel copy is added", "Öteleme: şekle dokun, mesafeyi gir; paralel kopya eklenir"),
    ("help_mirror", "Mirror: tap the shape, then the axis line; makes a mirror copy", "Aynala: önce şekle, sonra eksen çizgisine dokun; ayna kopyası"),
    ("help_array", "Array: tap the shape, then the step direction; enter the count", "Dizi: şekle, sonra adım yönüne dokun; adet gir, kopyalar dizilir"),
    ("help_rotate", "Rotate: tap the shape, then the pivot point; enter the angle", "Döndür: şekle, sonra pivot noktasına dokun; açıyı gir"),
    ("help_scale", "Scale: tap the shape, then the pivot point; enter the factor", "Ölçekle: şekle, sonra pivot noktasına dokun; katsayıyı gir"),
    ("help_box_select", "Box Select: drag; every shape inside the box is selected", "Kutu Seç: sürükle, kutuya giren tüm şekiller seçilir"),
    ("help_intersection", "Intersection: tap two shapes; a point is placed where they cross", "Kesişim: iki şekle dokun, kesiştikleri yere nokta konur"),
    ("help_show_construction", "Show or hide construction geometry", "Yardımcı geometriyi göster ya da gizle"),
    ("help_snap", "Snap: sticks to existing points and 45° angles while drawing", "Snap: çizerken mevcut noktalara ve 45°'lik açılara yapışır"),
    ("help_grid", "Grid: shows a guide grid and snaps points to it", "Izgara: kılavuz ızgarayı gösterir ve noktaları ona yapıştırır"),
    ("help_ortho", "Ortho: locks drawing to horizontal or vertical", "Ortho: çizimi yatay ya da dikey doğrultuya kilitler"),
    ("help_tangent", "Tangent: tap a line and a circle, or two circles", "Teğet: bir çizgi ile daireye ya da iki daireye dokun"),
    ("help_horizontal", "Horizontal: keeps the tapped line horizontal", "Yatay: dokunduğun çizgiyi yatay tutar"),
    ("help_vertical", "Vertical: keeps the tapped line vertical", "Dikey: dokunduğun çizgiyi dikey tutar"),
    ("help_parallel", "Parallel: tap two lines; they stay parallel", "Paralel: iki çizgiye dokun, birbirine paralel kalırlar"),
    ("help_coincident", "Coincident: tap a point, then another point, a shape or an axis", "Çakışık: önce bir noktaya, sonra başka bir noktaya, şekle ya da eksene dokun"),
    ("help_equal_length", "Equal length: two lines keep equal lengths, two circles/arcs equal radii", "Eş uzunluk: iki çizgiye dokun boyları, iki daire/yaya dokun yarıçapları eşit kalır"),
    ("help_fixed_point", "Fixed point: tap a point; it is locked to an X/Y coordinate", "Sabit nokta: bir noktaya dokun, X/Y koordinatına kilitlenir"),
    ("help_symmetric", "Symmetric: tap two points, then an axis; they mirror each other", "Simetri: iki noktaya, sonra eksene dokun; aynada takip ederler"),
    ("help_delete_constraint", "Delete constraint: tap a constraint icon on screen to remove it", "Kısıtlama sil: ekrandaki kısıtlama simgesine dokun, kaldırılır"),
    ("help_distance", "Distance: tap a line for its length, or two points for their distance", "Mesafe: çizgiye dokun boyunu, iki noktaya dokun aralığını ölçer"),
    ("help_radius", "Radius: tap an arc or circle to set its radius", "Yarıçap: yay ya da daireye dokun, yarıçap ölçüsü verir"),
    ("help_distance_h", "Horizontal distance: fixes the X difference between two points", "Yatay mesafe: iki nokta arasındaki X farkını sabitler"),
    ("help_distance_v", "Vertical distance: fixes the Y difference between two points", "Dikey mesafe: iki nokta arasındaki Y farkını sabitler"),
    ("help_angle", "Angle: tap two lines, or a line and an axis, to fix the angle", "Açı: iki çizgiye, ya da çizgi ve eksene dokun; açıyı sabitler"),

    # ☰ menüsü
    ("menu_undo", "Undo", "Geri Al"),
    ("menu_redo", "Redo", "İleri Al"),
    ("menu_delete_selected", "Delete Selected", "Seçileni Sil"),
    ("menu_toggle_construction", "Toggle Construction", "Yardımcı Yap/Kapa"),
    ("menu_recalculate", "Recalculate", "Yeniden Hesapla"),
    ("menu_zoom_fit", "Zoom to Fit", "Ekrana Sığdır"),
    ("menu_save", "Save", "Kaydet"),
    ("menu_save_as", "Save As", "Farklı Kaydet"),
    ("menu_export_dxf", "Export DXF", "DXF Dışa Aktar"),
    ("menu_open", "Open", "Aç"),
    ("menu_clear", "Clear", "Temizle"),
    ("menu_report_bug", "Report a Bug", "Hata Bildir"),
    ("default_file_name", "drawing", "cizim"),

    # Bildirimler
    ("toast_saved", "Saved", "Kaydedildi"),
    ("toast_save_error", "Save error: %1$s", "Kaydetme Hatası: %1$s"),
    ("toast_dxf_exported", "DXF exported", "DXF dışa aktarıldı"),
    ("toast_dxf_failed", "Could not write DXF", "DXF yazılamadı"),
    ("toast_not_a_project_file", "Not a valid project file", "Geçerli bir proje dosyası değil"),
    ("toast_opened", "Opened", "Açıldı"),
    ("toast_open_failed_invalid", "Could not open project: invalid file", "Proje açılamadı: dosya geçersiz"),
    ("toast_construction_shown", "Construction geometry shown", "Yardımcı geometri gösteriliyor"),
    ("toast_construction_hidden", "Construction geometry hidden", "Yardımcı geometri gizlendi"),
    ("toast_snap_on", "Snap on", "Snap etkin"),
    ("toast_snap_off", "Snap off", "Snap devre dışı"),
    ("toast_grid_on", "Grid on", "Izgara etkin"),
    ("toast_grid_off", "Grid off", "Izgara devre dışı"),
    ("toast_ortho_on", "Ortho on", "Ortho etkin"),
    ("toast_ortho_off", "Ortho off", "Ortho devre dışı"),
    ("toast_recalculated", "Recalculated", "Yeniden hesaplandı"),
    ("toast_draft_opened", "Unsaved drawing opened", "Kaydedilmemiş çizim açıldı"),
    ("toast_draft_open_failed", "Could not open the unsaved drawing", "Kaydedilmemiş çizim açılamadı"),
    ("toast_cleared", "Drawing cleared", "Çizim Temizlendi"),
    ("toast_select", "Select", "Seç"),
    ("toast_constraint_delete_failed", "Could not delete the constraint", "Kısıtlama silinemedi"),

    # Diyaloglar
    ("polygon_sides_title", "Number of Sides", "Kenar Sayısı"),
    ("polygon_min_sides", "At least 3 sides are required", "En az 3 kenar gerekli"),
    ("polygon_max_sides", "At most %1$d sides can be entered", "En fazla %1$d kenar girilebilir"),
    ("polygon_toast", "Polygon (%1$d sides)", "Çokgen (%1$d kenar)"),
    ("rotate_angle_hint", "Angle (°)", "Açı (°)"),
    ("rotate_count_hint", "Total count", "Toplam adet"),
    ("rotate_full_circle", "Full circle: equal spacing (360° / count)", "Tam tur: eşit aralık (360° / adet)"),
    ("rotate_angle_label", "Angle (°, counterclockwise) — between two successive copies", "Açı (°, saat yönünün tersine) — art arda iki kopya arası"),
    ("rotate_count_label", "Total count (including the original)", "Toplam adet (orijinal dahil)"),
    ("rotate_min_count", "Count must be at least 2", "Adet en az 2 olmalı"),
    ("invalid_angle", "Invalid angle", "Geçersiz açı"),
    ("invalid_value", "Invalid value", "Geçersiz değer"),
    ("enter_value", "Enter Value", "Değer Gir"),
    ("scale_make_copy", "Make a copy (tapped shape only)", "Kopya oluştur (yalnızca dokunulan şekil)"),
    ("fixed_point_title", "Fixed Point (X, Y)", "Sabit Nokta (X, Y)"),
    ("fixed_point_title_with", "Fixed Point: %1$s", "Sabit Nokta: %1$s"),

    # Hata bildirme
    ("bug_crash_title", "Bug Report", "Hata Raporu"),
    ("bug_crash_message", "The last session closed unexpectedly. Would you like to send a bug report?",
     "Son oturum beklenmedik şekilde kapandı. Hata raporu göndermek ister misiniz?"),
    ("bug_item_scene", "Your drawing (the scene as it is now)", "Çiziminiz (sahnenin şu anki hali)"),
    ("bug_item_recording", "The touch / tool recording of this session (including the drawing at session start)",
     "Bu oturumdaki dokunma / araç kaydı (oturum başındaki çizim dahil)"),
    ("bug_item_recording_older", "An older recording of this session", "Bu oturumun daha eski kaydı"),
    ("bug_item_prev_recording", "The touch / tool recording of the previous session that closed unexpectedly (including its drawing)",
     "Beklenmedik kapanan önceki oturumun dokunma / araç kaydı (o oturumun çizimi dahil)"),
    ("bug_item_prev_recording_older", "An older recording of the previous session that closed unexpectedly",
     "Beklenmedik kapanan önceki oturumun daha eski kaydı"),
    ("bug_item_exit_reason", "The exit reason reported by Android and error details (stack trace)",
     "Android'in bildirdiği kapanma nedeni ve hata ayrıntısı (yığın izi)"),
    ("bug_item_note", "The description you write", "Yazdığınız açıklama"),
    ("bug_item_device", "App version, device model and Android version", "Uygulama sürümü, cihaz modeli ve Android sürümü"),
    ("bug_consent_header", "The report will contain:", "Raporda şunlar olacak:"),
    ("bug_consent_privacy",
     "No personal information (name, location, account) is added. The report is not sent anywhere by itself: "
     "pressing Send opens the share menu, and you choose where to send it (email, message, save to file…).",
     "Kişisel bilgi (ad, konum, hesap) EKLENMEZ. Rapor kendiliğinden hiçbir yere gönderilmez: "
     "Gönder'e basınca paylaşım menüsü açılır, nereye göndereceğinizi (e-posta, mesaj, dosyaya kaydet…) siz seçersiniz."),
    ("bug_prompt_after_crash", "What were you doing before it closed? (optional)", "Kapanmadan önce ne yapıyordunuz? (isteğe bağlı)"),
    ("bug_prompt", "Briefly describe the problem: what did you do, what did you expect, what happened?",
     "Sorunu kısaca anlatın: ne yaptınız, ne bekliyordunuz, ne oldu?"),
    ("bug_note_hint", "Description", "Açıklama"),
    ("bug_zip_failed", "Could not prepare the bug report", "Hata raporu hazırlanamadı"),
    ("bug_share_subject", "SimpleSketch bug report (%1$s, %2$s)", "SimpleSketch hata raporu (%1$s, %2$s)"),
    ("bug_share_text", "SimpleSketch bug report attached.", "SimpleSketch hata raporu ektedir."),
    ("bug_share_chooser", "Share bug report", "Hata raporunu paylaş"),
    ("bug_share_failed", "Could not open sharing", "Paylaşım açılamadı"),
]


def esc(v: str) -> str:
    v = v.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    v = v.replace("\\", "\\\\").replace("'", "\\'").replace('"', '\\"').replace("\n", "\\n")
    if v[:1] in ("@", "?"):
        v = "\\" + v
    return v


def write(path: str, col: int, header: str) -> None:
    lines = ['<?xml version="1.0" encoding="utf-8"?>',
             f'<!-- {header} ÜRETİLDİ: tools/strings_table.py — elle düzenleme, tabloyu değiştirip yeniden üret. -->',
             '<resources>']
    for row in S:
        if row[0] == "app_name" and col == 2:
            continue                      # çevrilmez; yalnız varsayılanda
        extra = ' translatable="false"' if row[0] == "app_name" and col == 1 else ""
        lines.append(f'    <string name="{row[0]}"{extra}>{esc(row[col])}</string>')
    lines.append('</resources>\n')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


if __name__ == "__main__":
    keys = [r[0] for r in S]
    dup = {k for k in keys if keys.count(k) > 1}
    assert not dup, f"yinelenen anahtar: {dup}"
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "app", "src", "main", "res")
    write(os.path.join(root, "values", "strings.xml"), 1, "İngilizce (varsayılan).")
    write(os.path.join(root, "values-tr", "strings.xml"), 2, "Türkçe.")
    print(f"{len(S)} metin yazıldı")
