# Regras ProGuard mínimas para DJI MSDK v5 e Java-WebSocket
-keep class dji.** { *; }
-dontwarn dji.**
-keep class com.cySdkyc.** { *; }
-dontwarn com.cySdkyc.**
-keep class org.java_websocket.** { *; }
-dontwarn org.java_websocket.**
