// SPDX-License-Identifier: GPL-3.0-or-later
import org.jetbrains.kotlin.gradle.dsl.JvmTarget
import java.security.MessageDigest

plugins {
    id("com.android.application")
    id("org.jetbrains.kotlin.android")
}

val expectedBr23LoaderSha256 =
    "7384429e33ee1f340fbffe46aa928a0099c163e1374a40f6f9f27468a6f16ddf"
val bundleBr23Loader = providers.gradleProperty("bundleBr23Loader")
    .map { it.equals("true", ignoreCase = true) }
    .getOrElse(false)

val stagedLoaderDir = layout.buildDirectory.dir("generated/chituLoaderAssets")

val stageOptionalBr23Loader = tasks.register("stageOptionalBr23Loader") {
    outputs.dir(stagedLoaderDir)
    doLast {
        val outDir = stagedLoaderDir.get().asFile
        outDir.deleteRecursively()
        outDir.mkdirs()
        if (!bundleBr23Loader) {
            return@doLast
        }
        val src = rootProject.file("../../third_party/jl-uboot-tool/data/loaderblobs/usb/br23loader.bin")
        if (!src.isFile) {
            throw GradleException(
                "bundleBr23Loader=true requires ${src.absolutePath}. " +
                    "Run `python3 tools/fetch_deps.py --skip-toolchain --skip-sdk` first."
            )
        }
        val bytes = src.readBytes()
        val digest = MessageDigest.getInstance("SHA-256").digest(bytes)
            .joinToString("") { "%02x".format(it) }
        if (digest != expectedBr23LoaderSha256) {
            throw GradleException(
                "br23loader.bin SHA-256 mismatch: got $digest, expected $expectedBr23LoaderSha256"
            )
        }
        val dst = outDir.resolve("loaders/br23loader.bin")
        dst.parentFile.mkdirs()
        dst.writeBytes(bytes)
    }
}

android {
    namespace = "dev.chitu.flasher"
    compileSdk = 35

    defaultConfig {
        applicationId = "dev.chitu.flasher"
        minSdk = 26
        targetSdk = 35
        versionCode = 1
        versionName = "1.0.2"

        testInstrumentationRunner = "androidx.test.runner.AndroidJUnitRunner"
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

    buildFeatures {
        viewBinding = true
        buildConfig = true
    }

    sourceSets {
        getByName("main") {
            assets.srcDir(stagedLoaderDir)
        }
    }

    testOptions {
        unitTests.isReturnDefaultValues = true
    }
}

tasks.named("preBuild") {
    dependsOn(stageOptionalBr23Loader)
}

kotlin {
    compilerOptions {
        jvmTarget.set(JvmTarget.JVM_17)
    }
}

dependencies {
    implementation("androidx.core:core-ktx:1.15.0")
    implementation("androidx.appcompat:appcompat:1.7.0")
    implementation("com.google.android.material:material:1.12.0")
    implementation("androidx.activity:activity-ktx:1.9.3")
    implementation("androidx.lifecycle:lifecycle-runtime-ktx:2.8.7")
    implementation("org.jetbrains.kotlinx:kotlinx-coroutines-android:1.9.0")

    testImplementation("junit:junit:4.13.2")
    testImplementation("org.jetbrains.kotlinx:kotlinx-coroutines-test:1.9.0")
}
