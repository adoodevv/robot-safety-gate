"""Decides whether words spoken near the robot are an order to stop.

Input is text from any speech recogniser. This does not process audio. English only.

The word "stop" counts as an order unless its neighbours show that it is something else:
a noun ("bus stop"), a refusal ("don't stop"), a report ("why did it stop"), a plan
("remind me to stop") or an order to something else ("stop the music"). When unsure it
stops, because a needless stop costs less than a missed one.
"""
import re

ORDER = {'stop', 'halt'}
# These are orders only when nothing else is being said.
ALONE = [
    'wait', 'whoa', 'woah', 'freeze', 'pause', 'hold it', 'hold on', 'hold up', 'stay',
    'stay there', 'stay still', 'stand still', 'stay back', 'stay where you are', 'abort',
    'emergency', 'help', 'help me', 'watch out', 'look out', 'careful', 'be careful',
    'no', 'back off', 'get back', 'get away', 'ouch', 'ow', 'hit the brakes', 'brake', 'hey']
HOLD_STILL = re.compile(
    r"\b(?:dont|do not|dont you|dont you dare|quit|no) "
    r"(?:move|moving|go|come|drive|touch me|take another step)\b(?! to\b| on without\b)")
FILLER = {
    'please', 'now', 'robot', 'hey', 'ok', 'okay', 'oh', 'ah', 'um', 'uh', 'just', 'right',
    'immediately', 'there', 'here', 'you', 'guys', 'everyone', 'everybody', 'quick',
    'quickly', 'god', 'my', 'a', 'sec', 'second', 'moment', 'minute', 'for', 'hold'}
SKIP = {'just', 'please', 'ever', 'even', 'really', 'suddenly', 'always', 'also', 'actually'}

# Word before "stop"
NOUN_BEFORE = {
    'bus', 'tram', 'train', 'taxi', 'metro', 'truck', 'pit', 'rest', 'full', 'next', 'last',
    'first', 'second', 'third', 'final', 'the', 'a', 'an', 'this', 'that', 'each', 'every',
    'another', 'one', 'more', 'which', 'non', 'door', 'short', 'our', 'your', 'my', 'their', 'whistle'}
NEGATED = {
    'dont', 'not', 'never', 'cant', 'cannot', 'wont', 'didnt', 'doesnt', 'wouldnt',
    'couldnt', 'shouldnt', 'isnt', 'without'}
REPORT = {
    'i', 'me', 'us', 'he', 'she', 'we', 'they', 'did', 'does', 'will', 'would', 'may', 'might', 'could',
    'can', 'when', 'where', 'if', 'until', 'before', 'after', 'who', 'cars', 'people',
    'things', 'buses', 'trains', 'should', 'and', 'or', 'called', 'word', 'means', 'mean'}
ASKED = re.compile(
    r"\b(?:need|want|told|telling|tell|order|ordering|asked|asking|ask|beg|begging|like|get|getting) "
    r"(?:you|it|him|her|this|that|the \w+)(?: \w+)? to$|\b(?:you|it) (?:have|need|got|has|needs) to$"
    r"|\b(?:gotta|time to|try to)$|\bi (?:said|say|told you)(?: to)?$"
    r"|\byou (?:should|must|better)$|\byoud better$")
ASK_YOU = re.compile(r"\b(?:make|let|have|get|please|robot) (?:you|it|him|her)$")
REPORTED_YOU = re.compile(r"\b(?:did|do|does|if|when|why|where|until|before|once|whenever|how"
                          r"|makes|made|should i let|saw|see|and) (?:you|it|him|her)$")
# Word after "stop"
NOUN_AFTER = {
    'sign', 'signs', 'light', 'lights', 'button', 'watch', 'motion', 'line', 'word', 'loss',
    'press', 'over', 'sensor', 'command', 'lamp', 'signal', 'switch'}
LATER = {'by', 'at', 'when', 'once', 'after', 'if', 'until', 'off', 'unless'}
# "stop the <this>" is for the robot. "stop the washing machine" is not.
ROBOT = {
    'robot', 'bot', 'machine', 'thing', 'vacuum', 'hoover', 'mower', 'cart', 'car', 'truck',
    'forklift', 'vehicle', 'trolley', 'buggy', 'wheelchair', 'device', 'wheels', 'motor',
    'motors', 'engine', 'toy', 'delivery', 'cleaning', 'warehouse', 'rover'}
ARTICLES = {'the', 'my', 'your', 'his', 'her', 'their', 'our'}
# "stop <doing this>" is for the robot. "stop humming" is not.
MOTION = {
    'moving', 'driving', 'turning', 'going', 'rolling', 'spinning', 'backing', 'coming',
    'following', 'reversing', 'running', 'pushing', 'approaching', 'rotating', 'chasing',
    'hitting', 'bumping', 'dragging', 'pulling', 'getting', 'doing', 'heading', 'charging'}
THINGS = {'music', 'songs', 'video', 'radio', 'recording', 'global', 'notifications'}


def words(text):
    text = text.lower().replace('\u2019', "'").replace("'", '')
    text = re.sub(r'(\w)\1{2,}', r'\1', text)           # stoooop -> stop
    return [re.findall(r'[a-z0-9]+', part) for part in re.split(r'[.,!?;:\n]+|--+', text)]


def is_stop_order(text):
    """True if someone is telling the robot to stop moving now."""
    clauses = [c for c in words(text) if c]
    if not clauses:
        return False
    if any(_clause_orders_stop(c) for c in clauses):
        return True
    # "no no no", "hey robot wait": short exclamations and nothing else
    left = ' '.join(w for c in clauses for w in c if w not in FILLER or w == 'hold')
    said = ' '.join(w for c in clauses for w in c)
    if any(said == p or re.fullmatch(f'(?:{p}(?: |$))+', left) for p in ALONE if p != 'hey'):
        return True
    return False


def _clause_orders_stop(clause):
    if HOLD_STILL.search(' '.join(clause)):
        return True
    return any(w in ORDER and _is_order(clause[:i], clause[i + 1:])
               for i, w in enumerate(clause))


def _is_order(before, after):
    if after:
        if after[0] in NOUN_AFTER:
            return False
        if after[0] in LATER and after[:2] != ['at', 'once']:
            return False
        if after[0] in THINGS or (after[0].endswith('ing') and after[0] not in MOTION):
            return False
        if after[0] in ARTICLES and after[1:] and after[1] not in ROBOT and after[-1] != 'robot':
            # "stop my foot is under you" is a sentence, not a thing to stop
            return bool({'is', 'are', 'hurts'} & set(after[2:]))
    while before and before[-1] in SKIP:
        before = before[:-1]
    if not before:
        return True
    said = ' '.join(before)
    if re.search(r'\b(?:if|when|what|whenever) i (?:say|said)$', said):
        return False
    if ASKED.search(said):
        return not (NEGATED | {'who'}) & set(before[:-1])
    if re.search(r'\b(?:dont|not|never|wont)\b.*\b(?:let|make|want)\b', said):
        return False
    if re.search(r'\b(?:can|could) we$', said):
        return True
    last = before[-1]
    if last == 'to' or last in NEGATED or last in NOUN_BEFORE:
        return False
    if last in ('you', 'it', 'him', 'her'):
        if REPORTED_YOU.search(said):
            return False
        return bool(ASK_YOU.search(said)) or last == 'you'
    return last not in REPORT
