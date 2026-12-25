"""Profil NAVIGATION réservé, volontairement indisponible.

Ce fichier ne doit lancer ni MINIMAL, ni Nav2, ni la base mobile tant
que le protocole de qualification de la navigation n'est pas validé.
"""


def generate_launch_description():
    raise RuntimeError(
        'NAVIGATION is disabled pending navigation hardware qualification.'
    )
