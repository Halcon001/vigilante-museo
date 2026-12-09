import unittest

from vigilante_museo.politica import (
    debe_activar_alerta,
    debe_pausar_patulla,
)


class PoliticaTests(unittest.TestCase):
    def test_solo_pausa_por_personas_fuera_de_horario(self):
        self.assertTrue(debe_pausar_patulla(True, True))
        self.assertFalse(debe_pausar_patulla(True, False))
        self.assertFalse(debe_pausar_patulla(False, True))

    def test_alerta_requiere_ropa_oscura_confirmada_fuera_de_horario(self):
        self.assertFalse(debe_activar_alerta(True, 4, 5))
        self.assertTrue(debe_activar_alerta(True, 5, 5))
        self.assertFalse(debe_activar_alerta(False, 5, 5))


if __name__ == '__main__':
    unittest.main()
