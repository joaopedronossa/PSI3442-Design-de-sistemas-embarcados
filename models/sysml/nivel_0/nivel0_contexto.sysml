package Nivel0_Contexto {
    doc /*
     * PSI3442 - Projeto de Sistemas Embarcados (P2 - Versao 2.5)
     * Modelo SysML 2.0 - Nivel 0: Contexto, Fronteiras, Fluxos e Requisitos.
     * Abrange Projeto 1 (Familiarizacao - Quadrado P01..P06) e
     * Projeto 2 (Identificacao e "Destruicao" Virtual de Baloes R01..R09)
     * com aeronave DJI Mini 4 Pro em ambiente interno (sala de aula, sem GNSS).
     * Ferramenta alvo: SysON (OMG SysML v2 textual import).
     */

    private import ScalarValues::*;

    // =========================================================================
    // 1. Fluxos de Informacao e Energia na Fronteira do Sistema
    // =========================================================================

    item def ComandoOperador {
        attribute tipo : String; // START, ABORT, PAUSE, SELECT_MISSION
        attribute timestamp_s : Real;
    }

    item def ConfiguracaoMissao {
        attribute arquivoOrigem : String;
        attribute projeto : String; // projeto1_familiarizacao | projeto2_baloes
        attribute seedAleatoriedade : Integer;
    }

    item def StatusObservabilidade {
        attribute estadoMissao : String;
        attribute alvoAtual : String;
        attribute distanciaEstimada_m : Real;
        attribute tempoContinuo_s : Real;
        attribute bateria_pct : Real;
        attribute alertaFalha : String;
    }

    item def LogEvidencia {
        attribute ambiente : String; // simulation | real_flight
        attribute escalaTempo : Real;
        attribute caminhoCsvTelemetria : String;
        attribute caminhoJsonlEventos : String;
        attribute caminhoResumoJson : String;
    }

    item def ObservacaoVisualAmbiente {
        attribute luzAmbienteLux : Real;
        attribute cenaBaloesEObstaculos : String;
    }

    item def ReacaoFisicaAmbiente {
        attribute distanciaPiso_m : Real;
        attribute fluxoOpticoPiso : String;
        attribute perturbacaoAr_mps : Real;
    }

    item def EmpuxoAerodinamico {
        attribute forcaVertical_N : Real;
        attribute torqueGuinada_Nm : Real;
    }

    item def EnergiaEletrica {
        attribute tensao_V : Real;
        attribute corrente_A : Real;
        attribute cargaRestante_pct : Real;
    }

    item def MedicaoReferenciaExterna {
        doc /* Medicao independente reservada exclusivamente a avaliacao pos-voo (R05). */
        attribute distanciaRealBalao_m : Real;
        attribute posicaoRealDrone_m : String;
        attribute incertezaMedicao_m : Real;
    }

    // =========================================================================
    // 2. Definicao de Portas de Fronteira
    // =========================================================================

    port def PortaOperador {
        in item comando : ComandoOperador;
        in item configuracao : ConfiguracaoMissao;
        out item status : StatusObservabilidade;
        out item logs : LogEvidencia;
    }

    port def PortaAmbienteFisico {
        in item cenaVisual : ObservacaoVisualAmbiente;
        in item retornoFisico : ReacaoFisicaAmbiente;
        out item empuxo : EmpuxoAerodinamico;
    }

    port def PortaEnergia {
        in item alimentacao : EnergiaEletrica;
    }

    port def PortaSimulacao {
        in item retornoSimulado : ReacaoFisicaAmbiente;
        in item cenaSimulada : ObservacaoVisualAmbiente;
        out item comandoSimulado : EmpuxoAerodinamico;
    }

    port def PortaAuditoriaExterna {
        in item observacaoExterna : EmpuxoAerodinamico;
        out item medicaoAvaliacao : MedicaoReferenciaExterna;
    }

    // =========================================================================
    // 3. Funcao Global (Nivel 0)
    // =========================================================================

    action def ExecutarMissoesAutonomasIndoor {
        doc /*
         * Funcao global do sistema de interesse: executar autonomamente em sala de aula
         * (ambiente interno sem GNSS confiavel) o voo de familiarizacao em quadrado (P1)
         * e a missao de deteccao, aproximacao <= 5 cm e permanencia >= 60 s junto a
         * baloes de cores-alvo (P2), sob supervisao de seguranca e registro auditavel.
         */
        in comando : ComandoOperador;
        in configuracao : ConfiguracaoMissao;
        in cena : ObservacaoVisualAmbiente;
        in retornoFisico : ReacaoFisicaAmbiente;
        out status : StatusObservabilidade;
        out logs : LogEvidencia;
    }

    // =========================================================================
    // 4. Sistema de Interesse (SOI) e Atores Externos (Nivel 0)
    // =========================================================================

    part def SistemaAutonomoRiscoBaloeiro {
        doc /*
         * Sistema de Interesse (SOI): integra aeronave DJI Mini 4 Pro, controle remoto
         * compativel (RC-N2/RC-N3), aplicacao Android (adaptador DJI MSDK v5), aplicacao
         * de missao em Python e estacao de acompanhamento do operador.
         * A aplicacao de missao NAO roda dentro do controlador de voo fechado do drone.
         */
        attribute modeloAeronave : String = "DJI Mini 4 Pro";
        attribute massaMax_kg : Real = 0.249;
        attribute dimensaoComprimento_m : Real = 0.298;
        attribute dimensaoLargura_m : Real = 0.373;
        attribute dimensaoAltura_m : Real = 0.101;
        attribute pontoReferenciaGeometrico : String = "bottom_chassis_sensor_plane_center";
        attribute usaGnssIndoor : Boolean = false;

        port portaOperador : PortaOperador;
        port portaAmbiente : PortaAmbienteFisico;
        port portaEnergia : PortaEnergia;
        port portaSim : PortaSimulacao;

        perform action funcaoGlobal : ExecutarMissoesAutonomasIndoor;
    }

    part def OperadorHumano {
        doc /* Inicia/interrompe a missao e mantem prioridade manual no radio RC-N2. */
        port portaSistema : ~PortaOperador;
    }

    part def AmbienteFisicoSalaDeAula {
        doc /* Sala de aula: piso, paredes, teto, mobiliario, iluminacao, baloes-alvo e nao alvo. */
        attribute alturaTetoNominal_m : Real = 3.0;
        attribute possuiGnssConfiavel : Boolean = false;
        port portaSistema : ~PortaAmbienteFisico;
    }

    part def FonteEnergiaBateria {
        doc /* Bateria inteligente Li-Po do Mini 4 Pro + baterias do RC-N2, Android e notebook. */
        port portaSistema : ~PortaEnergia;
    }

    part def AmbienteSimulacao3D {
        doc /* Ambiente de teste opcional (simulador 3D) para validacao previa sem aeronave. */
        attribute escalaTempoConfiguravel : Real = 50.0;
        port portaSistema : ~PortaSimulacao;
    }

    part def SistemaValidacaoIndependente {
        doc /*
         * Instrumentacao externa (trena, marcacao de piso, camera externa calibrada)
         * usada apenas para avaliar erros reais. PROIBIDA realimentacao ao controle (R05).
         */
        port portaAuditoria : PortaAuditoriaExterna;
    }

    // Contexto Operacional Instanciado (Nivel 0)
    part contextoOperacional {
        part soi : SistemaAutonomoRiscoBaloeiro;
        part operador : OperadorHumano;
        part salaDeAula : AmbienteFisicoSalaDeAula;
        part fonteEnergia : FonteEnergiaBateria;
        part simuladorTeste : AmbienteSimulacao3D;
        part validacaoExterna : SistemaValidacaoIndependente;

        connect operador.portaSistema to soi.portaOperador;
        connect salaDeAula.portaSistema to soi.portaAmbiente;
        connect fonteEnergia.portaSistema to soi.portaEnergia;
        connect simuladorTeste.portaSistema to soi.portaSim;
    }

    // =========================================================================
    // 5. Requisitos do Sistema (Projeto 1: P01..P06 | Projeto 2: R01..R09)
    // =========================================================================

    requirement def <'P01'> ReqP01_DecolagemEAltura {
        doc /* Decolar verticalmente e atingir 1,80 m em relacao ao piso, declarando e mantendo ponto de referencia geometrico unico. */
        attribute alturaAlvo_m : Real = 1.80;
    }

    requirement def <'P02'> ReqP02_QuadradoHorizontal {
        doc /* Executar quadrado horizontal de 1,50 m mantendo 1,80 m nos vertices A(0;0), B(1,5;0), C(1,5;1,5), D(0;1,5) em referencial local. */
        attribute ladoQuadrado_m : Real = 1.50;
        attribute alturaNominal_m : Real = 1.80;
    }

    requirement def <'P03'> ReqP03_Permanencia60sVertices {
        doc /* Pairar por >= 60 s continuos em A, B, C e D; ao retornar a A estabilizar para pouso sem segunda espera de 60 s. */
        attribute tempoMinimoVertice_s : Real = 60.0;
    }

    requirement def <'P04'> ReqP04_RetornoEPousoSuave {
        doc /* Retornar a A e pousar suavemente com reducao controlada da velocidade vertical, confirmando pouso por telemetria e registro. */
    }

    requirement def <'P05'> ReqP05_ToleranciasEReinicio {
        doc /* Definir previamente tolerancias de posicao (0,20 m), altura (0,15 m), velocidade hover (0,15 m/s) e toque (0,20 m/s); reiniciar contagem se excedidas. */
        attribute tolXY_m : Real = 0.20;
        attribute tolZ_m : Real = 0.15;
        attribute limVelHover_mps : Real = 0.15;
        attribute limVelToqueZ_mps : Real = 0.20;
    }

    requirement def <'P06'> ReqP06_ArquiteturaSysMLELogs {
        doc /* Modelo SysML 2.0 (niveis 0, 1, n), codigo executavel, configuracao, logs separados (real vs sim) e estados de decolagem, deslocamento, permanencia, retorno, pouso e falha. */
    }

    requirement def <'R01'> ReqR01_ConfiguracaoBaloes {
        doc /* Carregar cores-alvo, limites de tempo, condicoes iniciais, parametros da missao e cenario de simulacao de arquivo documentado. */
    }

    requirement def <'R02'> ReqR02_PercepcaoCamera {
        doc /* Detectar e classificar baloes (alvo vs nao alvo) a partir da camera do drone em voo real, tratando FOV, resolucao, iluminacao e oclusoes. */
    }

    requirement def <'R03'> ReqR03_AutonomiaMissaoBaloes {
        doc /* Executar busca, selecao de alvo, aproximacao, confirmacao, afastamento e proximo alvo autonomamente; operador apenas inicia/interrompe. */
    }

    requirement def <'R04'> ReqR04_Distancia5cmEPermanencia60s {
        doc /* Manter 0 < d <= 0,05 m entre superficie do balao e envelope externo do drone (incluindo helices) por >= 60 s continuos sem colisao, com reinicio em violacao e metodo de validacao independente. */
        attribute distanciaMaxAlvo_m : Real = 0.05;
        attribute tempoMinimoBalao_s : Real = 60.0;
    }

    requirement def <'R05'> ReqR05_EstimacaoSemVerdadeReferencia {
        doc /* Estimar distancia e estado apenas com observacoes disponiveis e justificar incerteza; medicoes de referencia nao podem alimentar o controle. */
    }

    requirement def <'R06'> ReqR06_RestricoesObstaculos {
        doc /* Evitar paredes, teto, piso, mobiliario e bexigas nao selecionadas com margens de afastamento declaradas e registro de violacoes. */
    }

    requirement def <'R07'> ReqR07_TratamentoFalhasIndoor {
        doc /* Tratar ausencia de alvos, perda de deteccao, distancia invalida, timeout, perda de comunicacao e bateria baixa com recuperacao/pouso seguro indoor (sem RTH por GNSS). */
    }

    requirement def <'R08'> ReqR08_ObservabilidadeELogs {
        doc /* Exibir estado da missao, alvo atual, distancia estimada, tempo, eventos e falhas em interface com logs exportaveis. */
    }

    requirement def <'R09'> ReqR09_Reprodutibilidade {
        doc /* Permitir execucao documentada em outro computador com dependencias, versoes, parametros e sementes de aleatoriedade identificadas. */
    }

    // Instancias dos requisitos no Nivel 0
    requirement p01 : ReqP01_DecolagemEAltura;
    requirement p02 : ReqP02_QuadradoHorizontal;
    requirement p03 : ReqP03_Permanencia60sVertices;
    requirement p04 : ReqP04_RetornoEPousoSuave;
    requirement p05 : ReqP05_ToleranciasEReinicio;
    requirement p06 : ReqP06_ArquiteturaSysMLELogs;
    requirement r01 : ReqR01_ConfiguracaoBaloes;
    requirement r02 : ReqR02_PercepcaoCamera;
    requirement r03 : ReqR03_AutonomiaMissaoBaloes;
    requirement r04 : ReqR04_Distancia5cmEPermanencia60s;
    requirement r05 : ReqR05_EstimacaoSemVerdadeReferencia;
    requirement r06 : ReqR06_RestricoesObstaculos;
    requirement r07 : ReqR07_TratamentoFalhasIndoor;
    requirement r08 : ReqR08_ObservabilidadeELogs;
    requirement r09 : ReqR09_Reprodutibilidade;
}
