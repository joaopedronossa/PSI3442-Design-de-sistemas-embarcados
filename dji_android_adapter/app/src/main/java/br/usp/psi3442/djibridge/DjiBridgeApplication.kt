package br.usp.psi3442.djibridge

import android.app.Application
import android.content.Context

/**
 * Application obrigatória para o DJI Mobile SDK v5 (>= v5.10.0).
 * Executa o carregador nativo da DJI antes da inicialização do SDKManager.
 */
class DjiBridgeApplication : Application() {
    override fun attachBaseContext(base: Context?) {
        super.attachBaseContext(base)
        com.cySdkyc.clx.Helper.install(this)
    }
}
