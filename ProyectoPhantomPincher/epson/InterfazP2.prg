' Ejemplo de interfaz del lado Epson con la estación 2 (para acordar con quien programa el Epson).
' NO está probado en RC+ ni en el robot: las rutinas TomarDeTransferencia, ColocarEnNido y
' ZonaSegura las completa el responsable del Epson. Ajustar la IP del PC supervisor.
' Placas de entrega (una por tipo): union=entrega_1, codo=entrega_2, tee=entrega_3, tubo=entrega_4 (ver README, 2.1).
' TomarDeTransferencia(tipo) debe ir a la placa de ese tipo.
' Trama recibida:  SOLICITUD;id;tipo;seq;total;receta   y   ENTREGADA;id;tipo;seq;total;receta

Function InterfazP2
    String linea$, campo$(0), id$
    Integer n

    SetNet #201, "192.168.0.10", 2001, CRLF, NONE, 0
    OpenNet #201 As Client
    WaitNet #201
    Print "Conectado al supervisor"

    Do
        If ChkNet(201) < 0 Then
            Error 8010            ' conexión perdida: detener y revisar
        EndIf
        If ChkNet(201) > 0 Then
            Line Input #201, linea$
            ParseStr linea$, campo$(), ";"
            id$ = campo$(1)
            Select campo$(0)
                Case "SOLICITUD"
                    ZonaSegura                      ' el Epson sale de la zona compartida
                    Print #201, "LIBRE;" + id$
                Case "ENTREGADA"
                    If TomarDeTransferencia(campo$(2)) Then
                        Print #201, "RECIBIDA;" + id$       ' vacío / sensor confirmado
                        Go ZonaEspera
                        Print #201, "ZONA_LIBRE;" + id$
                        If ColocarEnNido(campo$(2), Val(campo$(3))) Then
                            Print #201, "COLOCADA;" + id$   ' solo con orientación verificada
                        Else
                            Print #201, "FALLA;" + id$
                        EndIf
                    Else
                        Print #201, "FALLA;" + id$
                    EndIf
            Send
        EndIf
        Wait 0.05
    Loop
Fend
