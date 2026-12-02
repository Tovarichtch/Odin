// Odin for Android: libmain.so (CMakeLists.txt) in SDL's activity, the data
// of Odin among the assets. With Gradle 8.14:
//   gradle -p dist/android assembleRelease
plugins {
    id("com.android.application") version "8.7.3"
}

val odin = file("../..")
val data = layout.buildDirectory.dir("assets").get().asFile

android {
    namespace = "org.odin_emu.odin"
    compileSdk = 35
    defaultConfig {
        minSdk = 30
        targetSdk = 35
        ndk { abiFilters += "arm64-v8a" }
        externalNativeBuild {
            cmake {
                arguments += listOf("-DANDROID_STL=c++_shared", "-DODIN_BUNDLED_LIBS=ON", "-DODIN_NATIVE=OFF",
                                    "-DODIN_ASSETS=$data", "-DODIN_VERSION=" + (System.getenv("ODIN_VERSION") ?: ""))
            }
        }
    }
    externalNativeBuild {
        cmake { path = odin.resolve("CMakeLists.txt") }
    }
    sourceSets["main"].apply {
        manifest.srcFile("AndroidManifest.xml")
        java.srcDirs("src", odin.resolve("3rdparty/SDL/android-project/app/src/main/java"))
        assets.srcDir(data)
        res.srcDir(layout.buildDirectory.dir("res"))
    }
    // The debug key: an APK to try, not to publish
    buildTypes["release"].signingConfig = signingConfigs["debug"]
}

val icon by tasks.registering(Copy::class) {
    from(odin.resolve("dist/odin.png"))
    into(layout.buildDirectory.dir("res/mipmap"))
}
tasks.named("preBuild") { dependsOn(icon) }
// The data CMake lays out, before the assets are packed
tasks.matching { it.name.matches(Regex("merge(\\w+)Assets")) }.configureEach {
    dependsOn("externalNativeBuild" + name.removePrefix("merge").removeSuffix("Assets"))
}
