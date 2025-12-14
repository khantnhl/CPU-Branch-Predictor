#include "branch.h"
#include "predictor.h"

#include <stdint.h>
#include <cstring>

// base predictor = 2-bit counters
// bumping size to 16k so it has decent signal even when TAGE misses
// anything with 1u (u = unsigned) keeps the math from going negative
// log size = “how many address bits we keep” 
// 2^14 = 16384 = 16K slots
static const unsigned int BIMOD_LOG_SIZE       = 14;      // 16K entries
// actual table length 1u << 14 == 16384
static const unsigned int BIMOD_SIZE           = 1u << BIMOD_LOG_SIZE;
// start every counter at “weakly taken” (1) so it can swing fast
static const unsigned int BIMOD_INIT           = 1;       // weakly taken

// number of tagged tables + how many rows per table
// eight tagged tables stacked from short history to long history
static const unsigned int NUM_TAGE_TABLES      = 8;
// 2^11 = 2048 rows per table -> enough to keep collision low
static const unsigned int TAGE_LOG_ENTRIES     = 11;      // 2K entries per table
static const unsigned int TAGE_ENTRIES         = 1u << TAGE_LOG_ENTRIES;

// indices + tags mashed together
// Global History Register keeps 63 direction bits -> big histories
static const unsigned int MAX_HISTORY_BITS     = 63;
// path history = compressed “which PCs have we touched recently” -> 18 bits
static const unsigned int PATH_HISTORY_BITS    = 18;
// mask + shift are just helpers to keep path history wrapped
static const unsigned int PATH_HISTORY_MASK    = (1u << PATH_HISTORY_BITS) - 1u;
static const unsigned int PATH_HISTORY_SHIFT   = 1;

// Return Address Stack
// 32 frames is plenty for spec traces
static const unsigned int RAS_SIZE             = 32;
// indirect BTB uses 1K direct-mapped slots (2^10)
static const unsigned int IBTB_LOG_ENTRIES     = 10;      // 1K entries
static const unsigned int IBTB_ENTRIES         = 1u << IBTB_LOG_ENTRIES;

// use_alt_on_na saturates between these values
// bigger value = prefer alternate
static const int8_t       USE_ALT_MAX          = 15;
static const int8_t       USE_ALT_MIN          = -15;
// usefulness counter cap per TAGE entry
static const unsigned int USEFUL_MAX           = 3;
// allocation threshold -> how much “misprediction debt” before we grab new TAGE slots
static const unsigned int ALLOC_THRESHOLD      = 1;
// global counter
// if it hits, we wipe all usefulness so things can rotate
static const unsigned int ALLOC_COUNTER_MAX    = 255;
// never allocate more than 3 tables per branch, keeps write traffic sane
static const unsigned int MAX_ALLOC_PER_BRANCH = 3;

// tiny loop table numbers. 2^9 = 512 entries
static const unsigned int LOOP_LOG_ENTRIES     = 9;
static const unsigned int LOOP_ENTRIES         = 1u << LOOP_LOG_ENTRIES;
static const unsigned int LOOP_TAG_BITS        = 14;
static const unsigned int LOOP_ITER_MAX        = 1023;
static const unsigned int LOOP_CONF_MAX        = 7;
static const unsigned int LOOP_USE_THRESHOLD   = 5;

// actual history lengths per table
static const unsigned int HISTORY_LENGTHS[NUM_TAGE_TABLES] = {
	6, 11, 17, 26, 37, 49, 57, 63
};

// tag widths per table
// longer history → beefier tag 
static const unsigned int TAG_BITS[NUM_TAGE_TABLES] = {
	10, 10, 11, 12, 12, 13, 14, 14
};

// mask helpers
// we AND tags down so they don’t overflow their bit limits
static unsigned int tag_mask (unsigned int table) {
	return (1u << TAG_BITS[table]) - 1u;
}

// mashing the high 32 bits into the low 32 bits using XOR
static uint32_t mix32 (uint64_t value) {
	return static_cast<uint32_t>(value) ^ static_cast<uint32_t>(value >> 32);
}

// GHR mask keeps misc shifts from leaking extra bits if we ever tweak length
static const uint64_t GHR_MASK = (MAX_HISTORY_BITS >= 64) ? ~0ull : ((1ull << MAX_HISTORY_BITS) - 1ull);

// this struct is basically our inbox between predict() and update()
// we stash whatever info we’ll need after the branch resolves
class my_update : public branch_update {
public:
	unsigned int bim_index;
	int hit_table_index;
	int alt_table_index;
	bool conditional;
	bool base_prediction;
	bool provider_prediction;
	bool alt_prediction;
	bool final_prediction;
	bool alt_used;

	// snapshot of every table lookup so update() knows who to nudge
	unsigned int tage_indices[NUM_TAGE_TABLES];
	uint16_t tage_tags[NUM_TAGE_TABLES];
	bool tage_hits[NUM_TAGE_TABLES];

	// target prediction helpers
	bool ras_valid;
	unsigned int ras_prediction;

	bool ibtb_valid;
	unsigned int ibtb_index;
	unsigned int ibtb_prediction;
	
	// loop predictor state
	bool loop_valid;
	bool loop_used;
	bool loop_prediction;
	unsigned int loop_index;
};

// the main character 
// bimodal + TAGE + RAS + IBTB + loop table 
class my_predictor : public branch_predictor {
public:

	// one row inside a tage table
	struct tage_entry {
		int8_t counter;
		uint16_t tag;
		uint8_t u; // usefulness (0 to 3). higher = more helpful
	};

	// indirect btb row: dumb direct-mapped thing
	struct ibtb_entry {
		unsigned int target;
		uint8_t valid;
	};

	// small loop tracker, because tight loops beat 2-bit counters
	struct loop_entry {
		uint16_t tag;
		uint16_t iter;
		uint16_t current;
		uint8_t confidence;
		uint8_t valid;
	};

	// set everything to defaults
	my_predictor (void) :
		ghr(0),
		path_history(0),
		ras_tos(-1),
		ras_count(0),
		use_alt_on_na(-4),
		alloc_counter(0),
		alloc_seed(1u) {
		std::memset(bimodal, BIMOD_INIT, sizeof(bimodal)); 
		
		// initialize TAGE tables
		for (unsigned int t = 0; t < NUM_TAGE_TABLES; ++t) {
			for (unsigned int i = 0; i < TAGE_ENTRIES; ++i) {
				tage[t][i].counter = BIMOD_INIT; // weakly taken
				tage[t][i].tag = 0;
				tage[t][i].u = 0;
			}
		}

		// initialize RAS
		std::memset(ras, 0, sizeof(ras));
		for (unsigned int i = 0; i < IBTB_ENTRIES; ++i) {
			ibtb[i].target = 0;
			ibtb[i].valid = 0;
		}

		// initialize loop table
		std::memset(loop_table, 0, sizeof(loop_table));
	}

	// predict -> do all the peeking without committing to anything yet
	virtual branch_update *predict (branch_info &b) {
		bi = b;

		// wipe + reinitialize the sketch for this branch
		u.conditional = (b.br_flags & BR_CONDITIONAL) != 0;
		u.hit_table_index = -1;
		u.alt_table_index = -1;
		u.base_prediction = false;
		u.provider_prediction = false;
		u.alt_prediction = false;
		u.final_prediction = false;
		u.alt_used = false;
		u.ras_valid = false;
		u.ras_prediction = 0;
		u.ibtb_valid = false;
		u.ibtb_prediction = 0;
		u.ibtb_index = compute_ibtb_index(b.address);
		u.loop_valid = false;
		u.loop_used = false;
		u.loop_prediction = false;
		u.loop_index = compute_loop_index(b.address);

		// record index + tag per table so update() doesn’t recompute later
		for (unsigned int t = 0; t < NUM_TAGE_TABLES; ++t) {
			u.tage_hits[t] = false;
			u.tage_indices[t] = compute_tage_index(t, b.address);
			u.tage_tags[t] = compute_tage_tag(t, b.address);
		}

		// base predictor is always here for us
		bool base_pred = true;
		if (u.conditional) {
			u.bim_index = compute_bim_index(b.address);
			base_pred = bimodal[u.bim_index] >= 2;
		} else {
			u.bim_index = 0;
		}
		u.base_prediction = base_pred;

		int provider = -1;
		int alt = -1;
		bool provider_pred = base_pred;
		bool alt_pred = base_pred;

		if (u.conditional) {
			// walk tables from longest history down until we find matches
			for (int t = static_cast<int>(NUM_TAGE_TABLES) - 1; t >= 0; --t) {
				tage_entry &entry = tage[t][u.tage_indices[t]];
				if (entry.tag == u.tage_tags[t]) {
					u.tage_hits[t] = true;
					if (provider == -1) {
						provider = t;
						provider_pred = entry.counter >= 2;
					} else if (alt == -1) {
						alt = t;
						alt_pred = entry.counter >= 2;
					}
				}
			}
		}

		if (alt == -1) {
			alt_pred = base_pred;
		}

		// default answer -> base until someone convinces us otherwise
		bool final_pred = base_pred;
		bool use_alt = false;

		if (u.conditional && provider != -1) {
			// provider hit! 
			// decide to vibe with it or alternate
			tage_entry &pe = tage[provider][u.tage_indices[provider]];
			bool provider_counter_strong = (pe.counter == 0) || (pe.counter == 3);
			bool provider_counter_weak = (pe.counter == 1) || (pe.counter == 2);
			bool alt_valid = (alt != -1);

			if (alt_valid) {
				if ((pe.u == 0 && provider_counter_weak) ||
				    (!provider_counter_strong && use_alt_on_na >= 0)) {
					use_alt = true;
				}
			}

			final_pred = use_alt ? alt_pred : provider_pred;
			u.hit_table_index = provider;
			u.provider_prediction = provider_pred;
			u.alt_table_index = alt;
			u.alt_prediction = alt_pred;
			u.alt_used = use_alt;
		} else {
			u.hit_table_index = -1;
			u.alt_table_index = -1;
			u.provider_prediction = base_pred;
			u.alt_prediction = alt_pred;
			use_alt = false;
			final_pred = base_pred;
		}

		// try to predict “exit after N iterations
		u.loop_prediction = final_pred;
		loop_entry &le = loop_table[u.loop_index];
		uint16_t loop_tag = compute_loop_tag(b.address);
		bool loop_match = le.valid && le.tag == loop_tag;
		bool loop_can_predict = false;
		bool loop_pred = final_pred;
		if (loop_match && le.iter > 0 && le.confidence >= LOOP_USE_THRESHOLD) {
			loop_can_predict = true;
			loop_pred = (le.current < le.iter);
		}

		if (loop_can_predict) {
			u.loop_valid = true;
			bool provider_strong = false;
			if (provider != -1) {
				tage_entry &pe = tage[provider][u.tage_indices[provider]];
				provider_strong = ((pe.counter == 0) || (pe.counter == 3)) && (pe.u > 0);
			}
			if (!provider_strong || le.confidence >= LOOP_CONF_MAX - 1) {
				final_pred = loop_pred;
				u.loop_used = true;
				u.loop_prediction = loop_pred;
			}
		}

		u.final_prediction = final_pred;
		u.direction_prediction(final_pred);

		unsigned int target_pred = 0;
		if (b.br_flags & BR_RETURN) {
			if (!ras_empty()) {
				u.ras_valid = true;
				u.ras_prediction = ras_top();
				target_pred = u.ras_prediction;
			}
		} else if (b.br_flags & BR_INDIRECT) {
			const ibtb_entry &entry = ibtb[u.ibtb_index];
			if (entry.valid) {
				u.ibtb_valid = true;
				u.ibtb_prediction = entry.target;
				target_pred = entry.target;
			}
		}
		u.target_prediction(target_pred);

		return &u;
	}

	// update -> we finally find out if we were right or adjust if not
	virtual void update (branch_update *u_base, bool taken, unsigned int target) {
		my_update *mu = static_cast<my_update*>(u_base);

		if (mu->conditional) {
			// ticket check: mispred = we owe the allocation bank
			bool final_wrong = (mu->final_prediction != taken);

			if (final_wrong) {
				if (alloc_counter < ALLOC_COUNTER_MAX) {
					++alloc_counter;
					if (alloc_counter == ALLOC_COUNTER_MAX) {
						reset_all_use_bits();
						alloc_counter = ALLOC_THRESHOLD;
					}
				}
			} else if (alloc_counter > 0) {
				--alloc_counter;
			}

			// refresh all the moving pieces using the receipts we stashed in my_update
			update_use_alt_on_na(*mu, taken);
			train_bimodal(*mu, taken);
			train_tage(*mu, taken);
			allocate_entries(*mu, taken, final_wrong);
			update_ghr(taken);
		}

		// non-direction helpers always run (calls/returns/indirects update even if branch unconditional)
		update_ras(mu->ras_valid, taken);
		update_ibtb(taken, target);
		update_loop_predictor(*mu, taken);
		update_path_history();
	}

private:
	my_update u; // sketch for predict()
	branch_info bi; // branch info for update()

	uint64_t ghr; // Global History Register
	uint32_t path_history; // Path History Register

	uint8_t bimodal[BIMOD_SIZE]; // Bimodal Predictor
	tage_entry tage[NUM_TAGE_TABLES][TAGE_ENTRIES]; // TAGE Tables

	unsigned int ras[RAS_SIZE]; // Return Address Stack
	int ras_tos;
	int ras_count;

	ibtb_entry ibtb[IBTB_ENTRIES];
	loop_entry loop_table[LOOP_ENTRIES];

	int8_t use_alt_on_na;
	uint8_t alloc_counter; 
	uint32_t alloc_seed; 

	// ras helpers (call/return stack life)
	bool ras_empty () const {
		return ras_count == 0;
	}

	unsigned int ras_top () const {
		return ras[ras_tos];
	}

	void ras_push (unsigned int addr) {
		ras_tos = ras_tos + 1;
		if (ras_tos >= static_cast<int>(RAS_SIZE)) {
			ras_tos = 0;
		}
		ras[ras_tos] = addr;
		if (ras_count < static_cast<int>(RAS_SIZE)) {
			++ras_count;
		}
	}

	void ras_pop () {
		if (ras_count == 0) {
			return;
		}
		--ras_count;
		if (ras_count == 0) {
			ras_tos = -1;
		} else {
			ras_tos = ras_tos - 1;
			if (ras_tos < 0) {
				ras_tos += static_cast<int>(RAS_SIZE);
			}
		}
	}

	// index helpers for all the tables
	unsigned int compute_bim_index (unsigned int address) const {
		return (address >> 2) & (BIMOD_SIZE - 1u);
	}

	// compute TAGE index
	unsigned int compute_tage_index (unsigned int table, unsigned int address) const {
		// grab just the history length this table cares about
		uint64_t hist_full = mask_history(HISTORY_LENGTHS[table]);
		// fold high + low bits together to avoid aliasing
		uint32_t hist_mix = mix32(hist_full);
		unsigned int shift = (HISTORY_LENGTHS[table] > 16) ? 16 : HISTORY_LENGTHS[table];
		hist_mix ^= mix32(hist_full >> shift);
		// PC slice + history slice + path history all smashed together
		uint32_t pc_part = (address >> 2) ^ (address >> (table + 3));
		uint32_t path_part = (path_history << 1) ^ (path_history >> (table + 1));
		uint32_t mix = pc_part ^ hist_mix ^ (hist_mix >> (TAGE_LOG_ENTRIES - 2)) ^ path_part;
		return mix & (TAGE_ENTRIES - 1u);
	}

	uint16_t compute_tage_tag (unsigned int table, unsigned int address) const {
		uint64_t hist_full = mask_history(HISTORY_LENGTHS[table]);
		uint32_t folded = mix32(hist_full) ^ mix32(hist_full >> 11);
		folded ^= (path_history >> (table + 1));
		uint32_t tag = (address >> 2) ^ (address >> (table + 5)) ^ folded;
		return static_cast<uint16_t>(tag & tag_mask(table));
	}

	unsigned int compute_ibtb_index (unsigned int address) const {
		return (address >> 2) & (IBTB_ENTRIES - 1u);
	}

	uint64_t mask_history (unsigned int length) const {
		if (length == 0) {
			return 0;
		}
		if (length >= MAX_HISTORY_BITS) {
			return ghr;
		}
		return ghr & ((1ull << length) - 1ull);
	}

	// adjust -> should we trust provider or alternate
	void update_use_alt_on_na (const my_update &mu, bool taken) {
		if (mu.hit_table_index == -1 || mu.alt_table_index == -1) {
			return;
		}
		if (mu.provider_prediction == mu.alt_prediction) {
			return;
		}
		if (mu.provider_prediction == taken) {
			if (use_alt_on_na < USE_ALT_MAX) {
				++use_alt_on_na;
			}
		} else {
			if (use_alt_on_na > USE_ALT_MIN) {
				--use_alt_on_na;
			}
		}
	}

	// standard 2-bit counter update
	void train_bimodal (const my_update &mu, bool taken) {
		uint8_t &ctr = bimodal[mu.bim_index];
		if (taken) {
			if (ctr < 3) {
				++ctr;
			}
		} else {
			if (ctr > 0) {
				--ctr;
			}
		}
	}

	// bump provider / alternate counters + usefulness bits
	void train_tage (const my_update &mu, bool taken) {
		if (mu.hit_table_index == -1) {
			if (mu.alt_table_index != -1 && mu.alt_used) {
				update_alt_counter(mu.alt_table_index, mu.tage_indices[mu.alt_table_index], taken);
			}
			return;
		}

		tage_entry &entry = tage[mu.hit_table_index][mu.tage_indices[mu.hit_table_index]];

		if (mu.alt_used && mu.alt_table_index != -1) {
			update_alt_counter(mu.alt_table_index, mu.tage_indices[mu.alt_table_index], taken);
		}

		if (taken) {
			if (entry.counter < 3) {
				++entry.counter;
			}
		} else {
			if (entry.counter > 0) {
				--entry.counter;
			}
		}

		bool alt_pred = (mu.alt_table_index != -1) ? mu.alt_prediction : mu.base_prediction;
		if (mu.provider_prediction == taken && alt_pred != taken) {
			if (entry.u < USEFUL_MAX) {
				++entry.u;
			}
		} else if (mu.provider_prediction != taken && alt_pred == taken) {
			if (entry.u > 0) {
				--entry.u;
			}
		} else if (mu.alt_used && entry.u > 0) {
			--entry.u;
		}
	}

	void update_alt_counter (int table, unsigned int index, bool taken) {
		if (table < 0) {
			return;
		}
		tage_entry &alt_entry = tage[table][index];
		if (taken) {
			if (alt_entry.counter < 3) {
				++alt_entry.counter;
			}
		} else {
			if (alt_entry.counter > 0) {
				--alt_entry.counter;
			}
		}
	}

	// when we blow a branch (or think base is weak) grab empty slots in longer tables
	void allocate_entries (const my_update &mu, bool taken, bool final_wrong) {
		bool should_allocate = final_wrong;

		// if we didn’t have a provider and the base counter is weakly taken, upgrade this branch
		if (!should_allocate && mu.hit_table_index == -1) {
			uint8_t base_ctr = bimodal[mu.bim_index];
			if (base_ctr == 1 || base_ctr == 2) {
				should_allocate = true;
			}
		}

		// if provider exists but has no usefulness and disagrees with alternate, give someone else a shot
		if (!should_allocate && mu.hit_table_index != -1) {
			tage_entry &entry = tage[mu.hit_table_index][mu.tage_indices[mu.hit_table_index]];
			if (entry.u == 0 && mu.provider_prediction != mu.alt_prediction) {
				should_allocate = true;
			}
		}

		// nothing to do, provider/base have it handled
		if (!should_allocate) {
			return;
		}

		// we’re not allowed to spend unless the debt counter says so
		if (alloc_counter < ALLOC_THRESHOLD) {
			return;
		}

		// start allocating at the next longer-history table (or from the bottom if no provider)
		int start_table = (mu.hit_table_index == -1) ? 0 : (mu.hit_table_index + 1);
		if (start_table >= static_cast<int>(NUM_TAGE_TABLES)) {
			return;
		}

		unsigned int span = NUM_TAGE_TABLES - static_cast<unsigned int>(start_table);
		if (span == 0) {
			return;
		}
		unsigned int random_seed = next_alloc_random();
		unsigned int allocated = 0;

		for (unsigned int offset = 0; offset < span && allocated < MAX_ALLOC_PER_BRANCH; ++offset) {
			unsigned int pick = (random_seed + offset) % span;
			unsigned int table = static_cast<unsigned int>(start_table) + pick;
			if (mu.tage_hits[table]) {
				// skip tables where we already have a hit
				continue;
			}

			tage_entry &entry = tage[table][mu.tage_indices[table]];
			if (entry.u > 0) {
				// reduce usefulness and keep fishing; maybe next time this slot will open up
				--entry.u;
				continue;
			}

			// tag + weak bias so it can adapt in either direction quickly
			entry.tag = mu.tage_tags[table] & tag_mask(table);
			entry.counter = taken ? 2 : 1;
			entry.u = 0;
			++allocated;
		}
	}

	// slide in the real outcome bit -> update GHR
	void update_ghr (bool taken) {
		ghr = ((ghr << 1) | (taken ? 1ull : 0ull)) & GHR_MASK;
	}

	// calls push, returns (when correct) pop -> update RAS
	void update_ras (bool ras_pred_valid, bool taken) {
		if (bi.br_flags & BR_CALL) {
			if (taken) {
				ras_push(bi.address + 4);
			}
		} else if (bi.br_flags & BR_RETURN) {
			if (taken && ras_pred_valid) {
				ras_pop();
			}
		}
	}

	// keep indirect targets fresh -> update IBTB
	void update_ibtb (bool taken, unsigned int target) {
		if ((bi.br_flags & BR_INDIRECT) && taken) {
			ibtb_entry &entry = ibtb[compute_ibtb_index(bi.address)];
			entry.target = target;
			entry.valid = 1;
		}
	}

	// loop tracker logic
	// learns how many times we usually stay taken before bailing.
	void update_loop_predictor (const my_update &mu, bool taken) {
		if (!mu.conditional) {
			return;
		}
		unsigned int index = compute_loop_index(bi.address);
		loop_entry &entry = loop_table[index];
		uint16_t tag = compute_loop_tag(bi.address);
		bool match = entry.valid && entry.tag == tag;

		if (!match) {
			if (taken) {
				entry.valid = 1;
				entry.tag = tag;
				entry.iter = 0;
				entry.current = 1;
				entry.confidence = 0;
			} else {
				entry.valid = 0;
			}
			return;
		}

		if (taken) {
			if (entry.current < LOOP_ITER_MAX) {
				++entry.current;
			}
		} else {
			if (entry.current > 0) {
				if (entry.iter == entry.current && entry.iter != 0) {
					if (entry.confidence < LOOP_CONF_MAX) {
						++entry.confidence;
					}
				} else {
					entry.iter = entry.current;
					if (entry.iter > LOOP_ITER_MAX) {
						entry.iter = LOOP_ITER_MAX;
					}
					entry.confidence = 0;
				}
			} else {
				entry.confidence = 0;
			}
			entry.current = 0;
		}

		if (mu.loop_used) {
			if (mu.loop_prediction == taken) {
				if (entry.confidence < LOOP_CONF_MAX) {
					++entry.confidence;
				}
			} else {
				if (entry.confidence > 0) {
					--entry.confidence;
				}
			}
		}
	}

	void update_path_history () {
		path_history = ((path_history << PATH_HISTORY_SHIFT) ^ (bi.address >> 2)) & PATH_HISTORY_MASK;
	}

	// nuke usefulness when the allocation debt goes wild -> reset all usefulness bits
	void reset_all_use_bits () {
		for (unsigned int t = 0; t < NUM_TAGE_TABLES; ++t) {
			for (unsigned int i = 0; i < TAGE_ENTRIES; ++i) {
				tage[t][i].u = 0;
			}
		}
	}

	// generate a random number for allocation -> next_alloc_random
	unsigned int next_alloc_random () {
		alloc_seed = alloc_seed * 1103515245u + 12345u;
		return alloc_seed;
	}

	unsigned int compute_loop_index (unsigned int address) const {
		return (address >> 2) & (LOOP_ENTRIES - 1u);
	}

	uint16_t compute_loop_tag (unsigned int address) const {
		return static_cast<uint16_t>((address >> (LOOP_LOG_ENTRIES + 2)) & ((1u << LOOP_TAG_BITS) - 1u));
	}
};

