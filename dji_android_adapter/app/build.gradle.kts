import java.util.Properties

plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

val localProps = Properties().apply {
    val file = rootProject.file("local.properties")
    if (file.exists()) {
        file.inputStream().use { load(it) }
    }
}

val djiAppKey: String = localProps.getProperty("dji.appKey")
    ?: System.getenv("DJI_APP_KEY")
    ?: "SUBSTITUA_PELA_DJI_APP_KEY"

android {
    namespace = "br.usp.psi3442.djibridge"
    compileSdk = 34

    defaultConfig {
        applicationId = "br.usp.psi3442.djibridge"
        minSdk = 24
        targetSdk = 34
        versionCode = 1
        versionName = "1.0.0"

        manifestPlaceholders["DJI_APP_KEY"] = djiAppKey

        // DJI Mobile SDK v5 suporta exclusivamente arquitetura Android arm64-v8a
        ndk {
            abiFilters += listOf("arm64-v8a")
        }
    }

    buildTypes {
        release {
            isMinifyEnabled = false
            proguardFiles(
                getDefaultProguardFile("proguard-android-optimize.txt"),
                "proguard-rules.pro"
            )
        }
    }

    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_17
        targetCompatibility = JavaVersion.VERSION_17
    }

    kotlinOptions {
        jvmTarget = "17"
    }

    // Regra oficial do DJI MSDK v5 para preservar símbolos nativos das bibliotecas DJI
    packaging {
        jniLibs {
            useLegacyPackaging = true
            keepDebugSymbols += listOf(
                "*/*/libconstants.so",
                "*/*/libdji_innertools.so",
                "*/*/libdjibase.so",
                "*/*/libDJICSDKCommon.so",
                "*/*/libDJIFlySafeCore-CSDK.so",
                "*/*/libdjifs_jni-CSDK.so",
                "*/*/libDJIRegister.so",
                "*/*/libdjisdk_jni.so",
                "*/*/libDJIUpgradeCore.so",
                "*/*/libDJIUpgradeJNI.so",
                "*/*/libDJIWaypointV2Core-CSDK.so",
                "*/*/libdjiwpv2-CSDK.so",
                "*/*/libFlightRecordEngine.so",
                "*/*/libvideo-framing.so",
                "*/*/libwaes.so",
                "*/*/libagora-rtsa-sdk.so",
                "*/*/libc++.so",
                "*/*/libc++_shared.so",
                "*/*/libmrtc_28181.so",
                "*/*/libmrtc_agora.so",
                "*/*/libmrtc_core.so",
                "*/*/libmrtc_core_jni.so",
                "*/*/libmrtc_data.so",
                "*/*/libmrtc_log.so",
                "*/*/libmrtc_onvif.so",
                "*/*/libmrtc_rtmp.so",
                "*/*/libmrtc_rtsp.so"
            )
        }
    }
}

dependencies {
    // DJI Mobile SDK v5 (suporte ao Mini 4 Pro + RC-N2 / RC-N3)
    implementation("com.dji:dji-sdk-v5-aircraft:5.20.1")
    compileOnly("com.dji:dji-sdk-v5-aircraft-provided:5.20.1")

    // Servidor WebSocket RFC 6455 para a ponte Python <-> Android (20 Hz)
    implementation("org.java-websocket:Java-WebSocket:1.5.7")

    // AndroidX básico para tela de observabilidade e botões de emergência
    implementation("androidx.core:core-ktx:1.13.1")
    implementation("androidx.appcompat:appcompat:1.7.0")
    implementation("com.google.android.material:material:1.12.0")
}
