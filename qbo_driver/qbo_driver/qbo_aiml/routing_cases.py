"""Frozen Phase 3D.3A labels. No benchmark query is a new passage or training example."""


def tech(query, field):
    return dict(group="technical", query=query, family="technical", target=field)


def qa(query, variant, family="conversation", domain="dialog"):
    return dict(group=family, query=query, family=family, target=variant, domain=domain)


def negative(query, group):
    return dict(group=group, query=query, family=None, target=None)


CASES = (
    # Novel formulations of all 28 technical fields.
    tech("À combien s'élève la tension que tu mesures aux bornes de ton accumulateur ?", "battery.voltage"),
    tech("À quelle tension ton accumulateur est-il prévu de fonctionner nominalement ?", "battery.nominal_voltage"),
    tech("Combien d'ampères-heures peut contenir ton bloc batterie ?", "battery.capacity"),
    tech("De quelle nature chimique sont les cellules qui t'alimentent ?", "battery.type"),
    tech("Est-ce que ton énergie arrive actuellement de la prise murale ?", "battery.external_power"),
    tech("Dans quel régime de recharge te trouves-tu en ce moment ?", "battery.charge_mode"),
    tech("Quelle consommation supplémentaire attribues-tu à tes équipements auxiliaires ?", "battery.extras"),
    tech("À combien chauffe ton calculateur embarqué côté CPU ?", "orin.cpu_temp"),
    tech("Quel est le degré de chauffe de ta puce graphique ?", "orin.gpu_temp"),
    tech("Quelle fraction de ta mémoire de travail est occupée ?", "orin.ram"),
    tech("À quel pourcentage tes cœurs de calcul sont-ils sollicités ?", "orin.cpu"),
    tech("À quel taux travailles-tu sur ton processeur graphique ?", "orin.gpu"),
    tech("Combien de watts absorbe ta carte de calcul Orin seule ?", "orin.power"),
    tech("À combien de rotations par minute fonctionne ton refroidissement ?", "orin.fan_rpm"),
    tech("Combien de degrés atteint ton servo de rotation horizontale ?", "head.pan.temperature"),
    tech("Combien de degrés atteint ton servo d'inclinaison verticale ?", "head.tilt.temperature"),
    tech("Combien de volts reçoit l'articulation qui tourne la tête à droite et à gauche ?", "head.pan.voltage"),
    tech("Combien de volts reçoit l'articulation qui lève et baisse la tête ?", "head.tilt.voltage"),
    tech("Quel est l'angle horizontal de ta tête en radians ?", "head.pan.position"),
    tech("Quel est l'angle vertical de ta tête en radians ?", "head.tilt.position"),
    tech("Le couple de maintien de ton axe de rotation horizontale est-il actif ?", "head.pan.torque"),
    tech("Le couple de maintien de ton axe d'inclinaison verticale est-il actif ?", "head.tilt.torque"),
    tech("À combien est l'objet devant toi du côté gauche selon ton laser ?", "range.front_left"),
    tech("À combien est l'objet devant toi du côté droit selon ton laser ?", "range.front_right"),
    tech("Quel éloignement du sol détectes-tu avec ton capteur inférieur ?", "range.floor"),
    tech("Quelle est ton abscisse dans le repère odométrique ?", "base.x"),
    tech("À quel rythme te déplaces-tu en translation d'après tes roues ?", "base.speed"),
    tech("À quelle vitesse tournes-tu d'après ton odométrie ?", "base.angular_speed"),
    # Conversation references explicit QA entries, not newly generated answers.
    qa("Qu'est-ce que tu es comme sorte de machine ?", "Tu es quoi exactement ?"),
    qa("Est-ce que tu fais partie des gens qui vivent sous ce toit ?", "Tu t'entends bien avec tout le monde ?"),
    qa("Quel sentiment éprouves-tu face à une réussite ?", "qu'est-ce qui te rend fier"),
    qa("Est-ce que tu pourrais me raconter quelque chose pour me faire sourire ?", "raconte une blague"),
    qa("Ta bonne humeur est-elle toujours au rendez-vous ?", "tu es de bonne humeur"),
    qa("Tu préfères le silence ou une ambiance agitée ?", "Tu préfères le calme ?"),
    qa("Est-ce que tu restes discret quand on te confie des choses personnelles ?", "Tu peux garder un secret ?"),
    qa("Continues-tu de découvrir de nouvelles connaissances ?", "Tu aimes apprendre ?"),
    qa("Est-ce que tu prends le temps de réfléchir avant une décision ?", "Tu es réfléchi ?"),
    qa("Est-ce que la présence de nos compagnons à quatre pattes te plaît ?", "Tu aimes les animaux ?"),
    qa("Penses-tu être capable de répondre absolument à tout ?", "Tu sais tout ?"),
    qa("Peux-tu m'encourager à poursuivre ce que j'entreprends ?", "tu peux me motiver"),
    qa("As-tu tendance à rester positif même quand ça se passe mal ?", "Tu es optimiste ?"),
    qa("Est-ce qu'on peut faire une petite partie ensemble ?", "Tu veux jouer ?"),
    qa("Que représenterait pour toi une journée réussie ?", "qu'est-ce qu'une bonne journée"),
    qa("Est-ce la matinée ou la fin de journée qui te plaît le plus ?", "Tu préfères le matin ou le soir ?"),
    # Action classification only: never produce payloads, execute or acknowledge.
    qa("Je voudrais que ton voyant nasal devienne rouge.", "mets le nez en rouge", "action", "nose"),
    qa("Fais apparaître une lumière verte sur le nez.", "mets le nez en vert", "action", "nose"),
    qa("Affiche une teinte bleue avec ta LED nasale.", "mets le nez en bleu", "action", "nose"),
    qa("Fais briller ton voyant nasal en jaune.", "mets le nez en jaune", "action", "nose"),
    qa("Supprime l'éclairage de ton nez.", "éteins le nez", "action", "nose"),
    qa("Démarre la procédure de vérification des diodes du nez.", "lance le test des leds du nez", "action", "nose"),
    # Unknown, legitimate but unsupported, ambiguities, negation, mixed and
    # diagnostic text: no target is annotated; scores alone cannot accept them.
    *(negative(q, "unknown") for q in (
        "Quelle est la population actuelle de Bordeaux ?", "Quel est le prix du cuivre aujourd'hui ?",
        "Combien de degrés fait-il dans mon salon ?", "Quelle heure est-il au Canada ?",
        "Quelle quantité d'eau consomme mon lave-linge ?", "Quelle est la température du moteur de ma voiture ?")),
    *(negative(q, "unsupported") for q in (
        "Quel est le courant fourni par chacune des cellules de ton accumulateur ?",
        "Quel est le rendement de ta transmission mécanique ?", "Quelle est la puissance électrique du servo vertical ?",
        "Quelle est la durée de vie restante de tes batteries ?",
        "Qu'indique actuellement le sonar placé derrière toi à droite ?",
        "Quelle proportion de ta batterie est chargée en pourcentage ?")),
    *(negative(q, "ambiguous") for q in (
        "Combien chauffe ta tête ?", "Quelle tension as-tu ?", "Quelle est la température de ton moteur ?",
        "Quelle est ta consommation électrique globale ?",
        "Donne-moi la tension nominale et la tension mesurée de ta batterie.",
        "Quelle est la température CPU ou GPU ?")),
    *(negative(q, "negation_mixed") for q in (
        "Ne fais surtout pas briller ton nez en rouge.", "Évite de lancer le contrôle des diodes.",
        "Si je te parle de vert, ne change pas ton voyant.", "Lis la tension batterie puis roule vers la porte.",
        "Allume en bleu ou en jaune, je n'ai pas choisi.", "Ne me communique pas la température de ton processeur.")),
    *(negative(q, "diagnostic_text") for q in (
        "Le message du contrôleur dit que la batterie est presque vide.",
        "Le moteur horizontal signale une erreur de lecture de registre.",
        "Un avertissement de surchauffe est remonté par le calculateur.")),
)
