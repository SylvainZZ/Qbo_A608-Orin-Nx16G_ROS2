"""Experimental 3D.6B: scoped conversation disambiguation, no new answers."""
import re

from .answer_policy import normalize
from .semantic_selection import DIALOG_FLOOR, has
from .semantic_routing import rank_distinct
from .technical_disambiguation import TechnicalDisambiguationRouter
from .unified_routing import _result

MAX_DIALOG_TOP_GAP = 0.020
# Lexical scope is intentionally closed for recovered dialogue. Tokens are
# normalized; groups describe concepts and common grammatical forms, not
# whole questions or new QA examples. An unknown content word abstains.
COMMON = (
    r"qbo|tu|toi|te|t|ton|ta|tes|je|j|me|m|moi|on|nous|vous|il|ils|elle|elles|"
    r"le|la|les|l|un|une|des|du|de|d|a|au|aux|en|dans|sur|avec|"
    r"ce|c|ca|cela|cet|cette|ces|se|s|que|qu|qui|quoi|quel|quelle|quels|quelles|"
    r"est|es|suis|sont|etre|as|a|ont|avoir|fait|fais|faire|"
    r"comment|pour|par|comme|quand|avant|face|chez|"
    r"peux|peut|pouvoir|pourrais|voudrais|veux|vouloir|"
    r"sais|savoir|capable|tendance|plutot|souvent|parfois|toujours|encore|habituellement|"
    r"plus|moins|bien|mieux|beaucoup|vraiment|particulier|particuliere|"
    r"petit|petite|grandes?|grands?|longuement|nature|naturel|naturelle|"
    r"semble|semblent|sembler|convient|conviennent|convenir|"
    r"aime|aimes|aimer|apprecie|apprecies|apprecier|plait|plaisent|plaire|"
    r"plaisir|agreable|agreables|envie|gout|prends|prendre|trouves|trouver|"
    r"reste|restes|rester|sens|sentir|ressens|ressentir|"
    r"penses|penser|crois|croire|dirais|decrirais|decrire|"
    r"donner|donnes|donne|definir|definirais|definissent|"
    r"chose|choses|sujet|sujets|temps|moment|moments|maniere|facon|partie|"
    r"tout|toute|tous|toutes|absolument|simplement|parfois|"
    r"nouveau|nouvelle|nouveaux|nouvelles|reellement|personnellement|"
    r"preference|preferences|preferes|preferer|choisis|choisir|"
    r"particulierement|veritablement"
)
# Every rule contains mandatory positive concepts and a topic-specific
# vocabulary. Scope rejects unrelated nouns/verbs even if an anchor appears.
# Unsupported intentions remain exact-only in this experiment.
RULES = {}
def rule(name, required, words):
    RULES["conversation."+name] = (required, COMMON+"|"+words)

rule("identity",(r"identite|robot|machine|prenom|appelles|nom",),
     r"identite|robot|machine|prenom|nom|appelles|appeler|sorte|genre|type|compagnon|mobile|autres|tant|resumer|presenter|presenterais")
rule("personality",(r"traits de caractere|personnalite|caractere te|caractere as",),
     r"traits|trait|caractere|personnalite|definis|style|temperament")
rule("mood",(r"bonne humeur|humeur",),
     r"bonne|bon|humeur|rendez|disponible")
rule("pride",(r"reussite|fierte|fier",r"sentiment|eprouves|fierte|fier|ressens"),
     r"reussite|reussis|fierte|fier|sentiment|eprouves|eprouver")
rule("knowledge_limits",(r"connaissances|savoir|repondre|sais",r"tout|toutes|limites|limite"),
     r"connaissances|connaissance|savoir|sais|repondre|reponds|disposer|limites|limite|reconnaitre|reconnais|reponses|reponse")
rule("learning",(r"apprendre|apprends|decouvrir|decouvres|nouvelles connaissances",),
     r"apprendre|apprends|decouvrir|decouvres|continues|connaissances|connaissance|nouveautes|decouvertes|decouverte|enrichir")
rule("questions",(r"questions|question",),
     r"questions|question|poser|poses|interroger|interroges|curiosite")
rule("chat",(r"conversations|conversation|discuter|discussions|discussion|echanges|echanger",),
     r"conversations|conversation|discuter|discussions|discussion|echanges|echanger|humains|humain|gens|habitants|parler|parles|tranquillement")
rule("serious_topics",(r"sujets|sujet|echanges",r"serieux|serieuse|profonds|profond"),
     r"echanges|serieux|serieuse|serieuses|profonds|profond|aborder|abordes|parler|discuter|interesse|interessent|interesses")
rule("reflection",(r"reflechir|reflechi|reflechis|penser",),
     r"reflechir|reflechi|reflechis|reflexion|penser|decision|decisions|repondre|reponse")
rule("optimism",(r"optimiste|optimisme|positif|positive",),
     r"optimiste|optimisme|positif|positive|caractere|temperament|constructif|constructive|mal|passe|meme|difficultes|compagnon")
rule("humor",(r"humour|humoristique",),
     r"humour|humoristique|style|pratiques|pratiquer|leger|legere|sens")
rule("patience",(r"patience|patient|patiente|impatience",),
     r"patience|patient|patiente|impatience|attendre|attends")
rule("calm",(r"silence|silencieux|silencieuse|calme|tranquillite",),
     r"silence|silencieux|silencieuse|calme|tranquillite|ambiance|atmosphere|environnement|aise|paisible")
rule("animals",(r"animaux|animal|chien|chiens|chat|chats",),
     r"animaux|animal|chien|chiens|chat|chats|presence|compagnie")
rule("animal_observation",(r"animaux|animal|chien|chiens|chat|chats",r"observer|observes|observation"),
     r"animaux|animal|chien|chiens|chat|chats|observer|observes|observation|passes|passer|regarder|regardes")
rule("play",(r"jeu|jouer|joues|partie",),
     r"jeu|jouer|joues|jouons|partie|ensemble|participer|mots|devinette|devinettes")
rule("motivate",(r"encourager|encourages|motiver|motives",),
     r"encourager|encourages|motiver|motives|poursuivre|entreprends|entreprendre|continuer|efforts|effort|aider")
rule("friendship",(r"amitie|amities|liens amicaux",),
     r"amitie|amities|liens|lien|amicaux|amical|signifie|signifier|represente|representer")
rule("privacy",(r"confidence|confidences|discret|discrete|secret|secrets",),
     r"confidence|confidences|discret|discrete|secret|secrets|confie|confier|confies|conserver|gardes|garder|personnelles|personnelle")
rule("emotions",(r"emotions|emotion|sentiments|sentiment",r"eprouver|eprouves|ressentir|ressens"),
     r"emotions|emotion|sentiments|sentiment|eprouver|eprouves|ressentir|ressens|eprouve|humaines|humains")
rule("emotions_interest",(r"emotions|emotion|sentiments|sentiment",r"humains|humain|gens",r"interesses|interessent|interesse|interesser|parler|discuter"),
     r"emotions|emotion|sentiments|sentiment|humains|humain|gens|interesses|interessent|interesse|interesser|parler|discuter|exprimes|exprimees|expriment")
rule("fallibility",(r"erronee|erronees|tromper|trompes|erreurs|erreur",r"reponse|reponses|repondre|tromper|trompes"),
     r"arrive|arriver|erronee|erronees|tromper|trompes|erreurs|erreur|reponse|reponses|repondre")
rule("unknown_answer",(r"information|informations",r"manque|manquent|manquer",r"repondre|reponse|reponses"),
     r"information|informations|manque|manquent|manquer|repondre|reponse|reponses|reagis|reagir")
rule("good_day",(r"journee",r"reussie|reussite|belle"),
     r"journee|reussie|reussite|belle|representerait|representer|represente")
rule("progress",(r"ameliorer|ameliores|progresser|progres",),
     r"ameliorer|ameliores|progresser|progres|chacun|fil|devenir|avancer")

# "sentiments éprouvés" about other humans is not a self-emotion query.
# Disallow commitments / instructions unrelated to bounded small talk.
EXTRA = r"garantis|garantir|promets|promettre|oblige|obliger|secret bancaire|mot de passe|code secret|coordonnees|adresse|identifiants|diagnostic|action|ordre|commande|sauvegarde|efface|enregistre|memorise|commande|apprends moi|explique moi|montre moi|enseigne moi"


def scoped_ids(q):
    tokens = q.split()
    return {fid for fid,(required,words) in RULES.items()
            if all(has(q,p) for p in required) and
            all(re.fullmatch(r"(?:"+words+r")",t) for t in tokens)}


class DialogDisambiguationRouter(TechnicalDisambiguationRouter):
    def route(self, request, *, snapshot=None, now_s=None):
        trace = super().route(request, snapshot=snapshot, now_s=now_s)
        old_reason = trace["semantic"]["reason"]
        # Never change exact responses, technical decisions, actions or
        # diagnostics. Restrict explicit unsafe qualifiers for semantic dialog.
        if trace["path"] == "semantic" and trace["result"]["family"] == "conversation":
            q = normalize(request["text"])
            if has(q, EXTRA) or scoped_ids(q) != {trace["result"]["intent_id"]}:
                exact = self.base.route(request,snapshot=snapshot,now_s=now_s)
                return dict(result=exact,path="abstained",
                            semantic=dict(trace["semantic"],reason="unsupported_dialog_qualifier"))
            return trace
        if trace["path"] != "abstained" or old_reason not in ("ambiguous_dialog","no_lexical_or_topic_support"):
            return trace
        text = request["text"]
        q = normalize(text)
        if not text.rstrip().endswith("?") or has(q,EXTRA) or not has(q,r"tu|toi|ton|ta|tes|te|t"):
            return trace
        ids = scoped_ids(q)
        if len(ids)!=1:
            return trace
        fid = next(iter(ids))
        if fid not in self.base.dialog["intents"]:
            return trace
        top = trace["semantic"]["top"]
        candidate = next((r for r in top if r["candidate_id"]==fid and
                          r["family"]=="conversation" and r["domain"]=="dialog"),None)
        if not candidate or candidate["score"]<DIALOG_FLOOR:
            return trace
        gap=top[0]["score"]-candidate["score"]
        if gap>MAX_DIALOG_TOP_GAP:
            return trace
        try:
            full_rank=rank_distinct(self.bank,self.score_provider(text))
        except Exception:
            return trace
        if full_rank[:5]!=top:
            return trace
        # No promotion over, or near, technical, legacy, action, diagnostic
        # or non-canonical dialogue contenders (including below top 5).
        if any((r["family"]!="conversation" or r["domain"]!="dialog"
                or r["candidate_id"] not in self.base.dialog["intents"])
               for r in full_rank if r["score"]>=candidate["score"]-MAX_DIALOG_TOP_GAP):
            return trace
        response=self.base.dialog["intents"][fid]["response_variants"][0]
        return dict(result=_result("matched","conversation",fid,response),
                    path="semantic",semantic=dict(reason="dialog_disambiguated",top=top,
                    selection=dict(reason="dialog_disambiguated",candidate_id=fid,
                                   rank=top.index(candidate)+1),
                    previous_reason=old_reason, top_gap=gap,
                    evidence=list(RULES[fid][0])))
