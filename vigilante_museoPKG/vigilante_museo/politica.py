def debe_pausar_patulla(fuera_de_horario: bool, persona_detectada: bool) -> bool:
    return fuera_de_horario and persona_detectada


def debe_activar_alerta(
    fuera_de_horario: bool,
    imagenes_ropa_oscura: int,
    imagenes_seguidas: int,
) -> bool:
    return fuera_de_horario and imagenes_ropa_oscura >= imagenes_seguidas
