import org.gradle.kotlin.dsl.support.kotlinCompilerOptions
import org.jetbrains.kotlin.gradle.dsl.JvmTarget
import java.util.Properties

plugins {
    alias(libs.plugins.android.application)
    alias(libs.plugins.kotlin.android)
}

// Derlenen commit'in kısa hash'i (hata raporu için). git çalışmazsa derleme bozulmaz.
val gitShortHash: String = try {
    providers.exec {
        commandLine("git", "rev-parse", "--short", "HEAD")
        isIgnoreExitValue = true
    }.standardOutput.asText.get().trim().ifEmpty { "bilinmiyor" }
} catch (e: Exception) {
    "bilinmiyor"
}

android {
    namespace = "com.ms.simplesketch"
    compileSdk = 36

    defaultConfig {
        applicationId = "com.ms.simplesketch"
        minSdk = 24
        targetSdk = 36
        // Play'e her yüklemede versionCode BİR artırılır (Play aynı ya da küçük kodu reddeder);
        // versionName kullanıcıya görünen sürüm (ana.ara.yama).
        versionCode = 4
        versionName = "1.2.1"

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"
        // Hata raporunda (BugReport.kt) hangi koddan derlendiği: kısa git hash'i; git yoksa / depo değilse "bilinmiyor".
        buildConfigField("String", "GIT_HASH", "\"$gitShortHash\"")
        externalNativeBuild {
            cmake {
                cppFlags += "-std=c++17"
                arguments += listOf("-DANDROID_SUPPORT_FLEXIBLE_PAGE_SIZES=ON")
            }
        }
    }

    // İmza bilgileri git dışındaki local.properties'ten okunur; yoksa release imzasız derlenir.
    val localProperties = Properties().apply {
        val file = rootProject.file("local.properties")
        if (file.exists()) file.inputStream().use { load(it) }
    }
    val releaseStoreFile = localProperties.getProperty("RELEASE_STORE_FILE")

    signingConfigs {
        if (releaseStoreFile != null) {
            create("release") {
                storeFile = file(releaseStoreFile)
                storePassword = localProperties.getProperty("RELEASE_STORE_PASSWORD")
                keyAlias = localProperties.getProperty("RELEASE_KEY_ALIAS")
                keyPassword = localProperties.getProperty("RELEASE_KEY_PASSWORD")
            }
        }
    }

    buildTypes {
        release {
            if (releaseStoreFile != null) signingConfig = signingConfigs.getByName("release")
            // R8: Kotlin/Java kodu küçültülür, kullanılmayan kaynaklar atılır. JNI işlevleri varsayılan
            // kurallarla korunur (native → Kotlin geri çağrısı ya da yansıtma YOK, 2026-12-12 denetlendi).
            isMinifyEnabled = true
            isShrinkResources = true
            // C++ sembolleri AAB'ye: Play Console'daki yerel çökme yığınları okunabilir olsun.
            ndk { debugSymbolLevel = "FULL" }
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro"
            )
        }
        // Telefonda Play sürümünün YANINA kurulan deneme kopyası (Play kopyası Google'ın anahtarıyla imzalı,
        // yerel APK onun üzerine kurulamaz). Release ile aynı; yalnız paket adı ve uygulama adı (src/trial/res) farklı.
        // Play'e YÜKLENMEZ. Derleme: :app:assembleTrial
        create("trial") {
            initWith(getByName("release"))
            applicationIdSuffix = ".trial"
            versionNameSuffix = "-deneme"
            matchingFallbacks += "release"
        }
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_11
        targetCompatibility = JavaVersion.VERSION_11
    }

    kotlin {
        target {
            compilerOptions {
                optIn.add("kotlin.RequiresOptIn")
                jvmTarget.set(JvmTarget.JVM_11)
            }
        }
    }


    externalNativeBuild {
        cmake {
            path = file("src/main/cpp/CMakeLists.txt")
            version = "3.22.1"
        }
    }
    // Uygulama içi dil seçimi var (AppLanguage.kt): Play dil dilimlerini bölerse cihaz dili dışındaki
    // dilin metinleri indirilmez ve seçim çalışmaz. Bütün diller her cihaza gitsin (yalnız 2 dil, küçük).
    bundle {
        language { enableSplit = false }
    }
    buildFeatures {
        viewBinding = true
        buildConfig = true
    }
}

// Lisans metinleri uygulamaya girer (Hakkında → Açık kaynak lisansları). Tek kaynak depo kökündeki dosyalar.
abstract class CopyLicensesTask : DefaultTask() {
    @get:InputFiles
    @get:PathSensitive(PathSensitivity.NAME_ONLY)
    abstract val sources: ConfigurableFileCollection

    @get:OutputDirectory
    abstract val outputDir: DirectoryProperty

    @TaskAction
    fun copy() {
        val dir = outputDir.get().asFile.resolve("licenses").apply { mkdirs() }
        sources.forEach { it.copyTo(dir.resolve(it.name), overwrite = true) }
    }
}

androidComponents {
    onVariants { variant ->
        val task = tasks.register<CopyLicensesTask>("copy${variant.name.replaceFirstChar { it.uppercase() }}Licenses") {
            sources.from(rootProject.file("LICENSE"), rootProject.file("THIRD_PARTY_NOTICES.md"))
        }
        variant.sources.assets?.addGeneratedSourceDirectory(task, CopyLicensesTask::outputDir)
    }
}

dependencies {

    implementation(libs.androidx.core.ktx)
    implementation(libs.androidx.appcompat)
    implementation(libs.material)
    implementation(libs.androidx.constraintlayout)
    implementation(libs.androidx.recyclerview)
    testImplementation(libs.junit)
    androidTestImplementation(libs.androidx.junit)
    androidTestImplementation(libs.androidx.espresso.core)
}