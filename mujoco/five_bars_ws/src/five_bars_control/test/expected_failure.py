"""Décorateur « échec attendu » pour les tests launch_testing.

@unittest.expectedFailure ne fonctionne pas avec launch_testing : pour passer ses arguments
(proc_output, ...) aux tests, launch_testing enveloppe chaque méthode et la marque d'échec
attendu est perdue. Ce décorateur fait la même chose explicitement :
  * le test échoue comme prévu -> il est marqué « sauté » (skipped), avec le message d'échec ;
  * le test passe -> il ÉCHOUE avec « SUCCÈS INATTENDU » : la fonctionnalité est codée,
    il faut retirer le décorateur pour que le test protège à nouveau ce comportement.
"""

import functools


def expected_failure(reason):
    """Marque un test dont l'échec est connu et attendu (fonctionnalité pas encore codée)."""
    def decorator(test):
        @functools.wraps(test)
        def wrapper(self, *args, **kwargs):
            try:
                test(self, *args, **kwargs)
            except AssertionError as error:
                first_line = str(error).splitlines()[0] if str(error) else ""
                self.skipTest(f"ÉCHEC ATTENDU ({reason}) : {first_line}")
            else:
                self.fail(f"SUCCÈS INATTENDU : {reason} semble fait. "
                          "Retirer @expected_failure de ce test.")
        return wrapper
    return decorator
