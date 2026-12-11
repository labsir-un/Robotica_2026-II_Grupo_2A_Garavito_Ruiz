' Lab 3 - Epson T3-401S: dos huevos, recorrido de caballo, cada huevo recorre las 30 celdas (58 movimientos) en cubeta de 6 x 5
' Puntos (Robot Manager > Puntos, archivo robot1.pts):
'   P0 = centro de la celda 1 (esquina)   P1 = centro de la celda 6   P2 = centro de la celda 25
' Los tres con Z de toque (la ventosa apenas toca el huevo) y la misma mano (Hand).
' Las celdas se numeran de 1 a 30 por filas: Pallet(1, n).
' Salida de la ventosa: bit 9.   Inicio y fin: Home.

#define ALTO 30      ' mm que sube sobre la celda antes de bajar
#define ESPERA 0.5   ' s para formar o romper el vacio

Function main
    Motor On
    Power Low
    Speed 20
    Accel 20, 20
    Off 9
    Pallet 1, P0, P1, P2, 6, 5
    Home
    Call Mover(1, 9)    ' huevo 1
    Call Mover(30, 17)    ' huevo 2
    Call Mover(9, 5)    ' huevo 1
    Call Mover(17, 6)    ' huevo 2
    Call Mover(5, 18)    ' huevo 1
    Call Mover(6, 10)    ' huevo 2
    Call Mover(18, 29)    ' huevo 1
    Call Mover(10, 2)    ' huevo 2
    Call Mover(29, 16)    ' huevo 1
    Call Mover(2, 13)    ' huevo 2
    Call Mover(16, 24)    ' huevo 1
    Call Mover(13, 26)    ' huevo 2
    Call Mover(24, 28)    ' huevo 1
    Call Mover(26, 15)    ' huevo 2
    Call Mover(28, 20)    ' huevo 1
    Call Mover(15, 4)    ' huevo 2
    Call Mover(20, 7)    ' huevo 1
    Call Mover(4, 12)    ' huevo 2
    Call Mover(7, 3)    ' huevo 1
    Call Mover(12, 23)    ' huevo 2
    Call Mover(3, 11)    ' huevo 1
    Call Mover(23, 27)    ' huevo 2
    Call Mover(11, 22)    ' huevo 1
    Call Mover(27, 19)    ' huevo 2
    Call Mover(22, 30)    ' huevo 1
    Call Mover(19, 8)    ' huevo 2
    Call Mover(30, 17)    ' huevo 1
    Call Mover(8, 21)    ' huevo 2
    Call Mover(17, 6)    ' huevo 1
    Call Mover(21, 25)    ' huevo 2
    Call Mover(6, 10)    ' huevo 1
    Call Mover(25, 14)    ' huevo 2
    Call Mover(10, 2)    ' huevo 1
    Call Mover(14, 1)    ' huevo 2
    Call Mover(2, 13)    ' huevo 1
    Call Mover(1, 9)    ' huevo 2
    Call Mover(13, 26)    ' huevo 1
    Call Mover(9, 5)    ' huevo 2
    Call Mover(26, 15)    ' huevo 1
    Call Mover(5, 18)    ' huevo 2
    Call Mover(15, 4)    ' huevo 1
    Call Mover(18, 29)    ' huevo 2
    Call Mover(4, 12)    ' huevo 1
    Call Mover(29, 16)    ' huevo 2
    Call Mover(12, 23)    ' huevo 1
    Call Mover(16, 24)    ' huevo 2
    Call Mover(23, 27)    ' huevo 1
    Call Mover(24, 28)    ' huevo 2
    Call Mover(27, 19)    ' huevo 1
    Call Mover(28, 20)    ' huevo 2
    Call Mover(19, 8)    ' huevo 1
    Call Mover(20, 7)    ' huevo 2
    Call Mover(8, 21)    ' huevo 1
    Call Mover(7, 3)    ' huevo 2
    Call Mover(21, 25)    ' huevo 1
    Call Mover(3, 11)    ' huevo 2
    Call Mover(25, 14)    ' huevo 1
    Call Mover(11, 22)    ' huevo 2
    Home
Fend

' Lleva el huevo de la celda "desde" a la celda "hasta"
Function Mover(desde As Integer, hasta As Integer)
    Jump Pallet(1, desde) +Z(ALTO)
    Move Pallet(1, desde)
    On 9
    Wait ESPERA
    Move Pallet(1, desde) +Z(ALTO)
    Jump Pallet(1, hasta) +Z(ALTO)
    Move Pallet(1, hasta)
    Off 9
    Wait ESPERA
    Move Pallet(1, hasta) +Z(ALTO)
Fend
