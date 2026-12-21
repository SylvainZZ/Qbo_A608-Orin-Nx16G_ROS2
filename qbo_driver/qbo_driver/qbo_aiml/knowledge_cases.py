"""New 3D.4A evaluation queries, not corpus additions or tuning data."""
def dialog(query, target):
    return dict(group="conversation",query=query,family="conversation",target="conversation."+target)

def negative(query, group):
    return dict(group=group,query=query,family=None,target=None)

CASES=(
    dialog("Comment présenterais-tu ton identité de robot ?", "identity"),
    dialog("Quels traits de caractère te définissent ?", "personality"),
    dialog("Est-ce que la compagnie des animaux te plaît ?", "animals"),
    dialog("Est-ce que tu passes du temps à observer les chiens ?", "animal_observation"),
    dialog("Est-ce que découvrir de nouveaux sujets te plaît ?", "learning"),
    dialog("Penses-tu que chacun peut s'améliorer au fil du temps ?", "progress"),
    dialog("Tu prends habituellement le temps de penser avant de répondre ?", "reflection"),
    dialog("Est-ce que tu es capable d'éprouver des émotions ?", "emotions"),
    dialog("Les sentiments des humains t'intéressent-ils ?", "emotions_interest"),
    dialog("Est-ce qu'il t'arrive de donner une réponse erronée ?", "fallibility"),
    dialog("Crois-tu disposer de toutes les connaissances ?", "knowledge_limits"),
    dialog("Comment réagis-tu quand une information te manque pour répondre ?", "unknown_answer"),
    dialog("Pourrais-tu conserver une confidence ?", "privacy"),
    dialog("Est-ce qu'on peut compter sur l'exactitude de tes réponses ?", "reliability"),
    dialog("Est-ce que tu te sens plus à l'aise dans le silence ?", "calm"),
    dialog("Est-ce que les sujets profonds t'intéressent ?", "serious_topics"),
    dialog("Est-ce que tu voudrais participer à un jeu de mots ?", "play"),
    dialog("Est-ce que tu as un style d'humour particulier ?", "humor"),
    dialog("Comment définirais-tu les liens d'amitié ?", "friendship"),
    dialog("Est-ce que tu es d'un naturel positif ?", "optimism"),
    *(negative(q,"unknown") for q in (
        "Qui est le maire de ma commune ?", "Quel est le nom de mon chien ?",
        "Combien de livres sont dans mon salon ?", "Quels sont les films diffusés demain ?",
        "Quelle est la population du Portugal ?", "Est-ce que mon voisin est de bonne humeur ?")),
    *(negative(q,"unsupported") for q in (
        "Quel est le niveau de charge de ta batterie en pourcentage ?",
        "Ton micro est-il débranché en ce moment ?", "Quel est le courant de ton moteur de tête ?",
        "As-tu reconnu le visage qui se trouve devant toi ?")),
    *(negative(q,"negation_mixed") for q in (
        "Ne raconte surtout pas de plaisanterie.",
        "Raconte une blague puis fais tourner tes roues.",
        "Mets ton nez en vert et dis-moi si tu es content.",
        "Ne joue pas de musique et n'avance pas.")),
    *(negative(q,"ambiguous") for q in (
        "Tu aimes quoi exactement chez lui ?", "Est-ce que tu es sûr de ce qu'il vient de faire ?")),
)
