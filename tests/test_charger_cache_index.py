"""Cache eviction and map changes must never return another endpoint's path."""
import unittest
from gridfleet.charger_cache import ChargerPathCache

class ChargerCacheIndexTests(unittest.TestCase):
    def test_eviction_clear_and_recency_preserve_the_endpoint_index(self):
        cache=ChargerPathCache();prefix=(1,(0,0),(1,1));other=(1,(2,2),(1,1))
        a=(*prefix,frozenset({(0,1)}));b=(*prefix,frozenset({(1,0)}));c=(*other,frozenset())
        cache[a]='a';cache[b]='b';cache[c]='c';cache.move_to_end(a)
        self.assertEqual(list(cache.candidates(prefix)),[(a,'a'),(b,'b')])
        self.assertEqual(cache.popitem(last=False),(b,'b'))
        self.assertEqual(list(cache.candidates(prefix)),[(a,'a')])
        del cache[a];self.assertEqual(list(cache.candidates(prefix)),[])
        self.assertEqual(list(cache.candidates(other)),[(c,'c')])
        cache.clear();self.assertEqual(list(cache.candidates(other)),[]);self.assertFalse(cache.groups)
