#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "drawn_waveform.h"
#include "held_stroke_logic.h"

// A drawn or saved pattern whose carriage is held at the Force Limit: pure
// logic, no hardware.
//
// A drawing is played from a clock, 2 ms at a time, and that clock never
// waits. So the drawing's timing is kept by itself: what changes while
// something holds the carriage is only where the command is, never when.
//
//   1. The drawing is played as it was drawn until the carriage meets
//      something. The command then stops within brakeSeconds and waits there
//      while the drawing goes on out, and the carriage presses at the cap
//      (Held). It waits a short lead ahead of the carriage: more would not
//      press harder, and it is how far the carriage jumps when the obstacle
//      is gone all of a sudden. If the obstacle gives way, the command
//      follows with the same lead, never past the drawing.
//   2. Just before the drawing turns round the lead is taken out, so that the
//      way back starts at the carriage and not ahead of it.
//   3. The way back is the drawing's own, scaled to the distance the carriage
//      has to go (Rejoin): it starts when the drawing turns and ends when and
//      where the drawing next stands still below the carriage. From there on
//      the command is the drawing again.
//   4. A carriage that is free again before the turn catches up with the
//      drawing on the way out, so that both reach the turn together.
//
// These are held_stroke_logic.h's rules, which the Stroke Engine follows
// stroke by stroke, and they share its constants. The speed that is set is
// never changed, playback does not stop, and a dip of the drawing that stays
// further out than the carriage does not move it.
//
// Heights are steps of extension above the shallow end of the window, + is
// outwards. `carriage` readings must be in the same frame. Times are seconds,
// the drawing's own distances are cycles.
namespace drawn_hold {

enum class Mode : uint8_t {
    Drawing = 0,  // the command is the drawing
    Held = 1,     // it waits; the drawing is further out
    Rejoin = 2,   // a scaled piece of the drawing, up to a place where that stands still
    Settle = 3,   // the drawing, with what was left of a glide still coming out
};

// How far the command still is from where its mode wants it: it starts at
// `from`, moving at `speed`, and comes to nothing after `seconds`, at rest.
struct Glide {
    double from = 0, speed = 0;
    float seconds = 0;

    bool over(float at) const { return !(at < seconds); }
    double height(float at) const {
        if (over(at)) return 0;
        const double s = at / double(seconds), rest = 1 - s;
        return rest * rest * (from * (1 + 2 * s) + speed * seconds * s);
    }
    double speedAt(float at) const {
        if (over(at)) return 0;
        const double s = at / double(seconds);
        return (1 - s) * (speed - 3 * s * (2 * from / seconds + speed));
    }
    // The furthest out it gets, counted from where it ends.
    double furthest() const {
        double most = std::max(from, 0.);
        if (!(seconds > 0) || !(speed > 0)) return most;
        const double turn = speed / (3 * (2 * from / seconds + speed));
        if (turn > 0 && turn < 1) most = std::max(most, height(static_cast<float>(turn * seconds)));
        return most;
    }
};

// What a glide may ask of the motor (steps/s, steps/s2).
struct Pace {
    double speed = 0, acceleration = 0;
};

inline double glideSeconds(double from, double speed, double least, const Pace &pace) {
    from = std::abs(from);
    speed = std::abs(speed);
    double seconds = least;
    if (pace.speed > 0) seconds = std::max(seconds, 1.5 * from / pace.speed);
    // The cubic's acceleration is at most (6 from + 4 speed seconds) / seconds2.
    if (pace.acceleration > 0)
        seconds = std::max(seconds, (2 * speed + std::sqrt(4 * speed * speed + 6 * pace.acceleration * from)) /
                                        pace.acceleration);
    return seconds;
}

inline Glide glide(double from, double speed, double least, const Pace &pace) {
    return {from, speed, static_cast<float>(glideSeconds(from, speed, least, pace))};
}

// What a planned row carries on to the next one. Four whole words without
// padding: the row buffer stores the words that changed. A row that is just
// the drawing changes none of them.
struct Part {
    uint32_t key = 0;   // the plan's number and the mode
    float elapsed = 0;  // of the glide; stays at its end
    double left = 0;    // cycles to the turn (Held), or to where the drawing is met (Rejoin)

    Mode mode() const { return static_cast<Mode>(key & 3); }
    uint32_t plan() const { return key >> 2; }
    static uint32_t keyOf(uint32_t plan, Mode mode) { return plan << 2 | static_cast<uint32_t>(mode); }
};
static_assert(sizeof(Part) == 4 * sizeof(uint32_t), "no padding between the words of a part");

// What the command does from one row on. A new one gets the next number, and
// the first row planned with it starts at its beginning.
struct Plan {
    uint32_t number = 0;
    Mode mode = Mode::Drawing;
    double left = 0;     // as in Part, at the start
    double back = 0;     // Held: cycles from the turn to where the drawing is met
    double held = 0;     // Held: the height it waits at
    double meet = 0;     // the drawing's height where it is met
    double scale = 1;    // of the drawing's distance from there
    Glide lead;

    Part start() const { return {Part::keyOf(number, mode), 0, mode == Mode::Drawing ? 0 : left}; }

    // `drawing` is the drawing's own height at the same moment (not needed
    // while Held).
    double height(const Part &part, double drawing) const {
        switch (part.mode()) {
            case Mode::Held: return held + lead.height(part.elapsed);
            case Mode::Rejoin: return meet + (drawing - meet) * scale + lead.height(part.elapsed);
            case Mode::Settle: return drawing + lead.height(part.elapsed);
            default: return drawing;
        }
    }
    double speed(const Part &part, double drawingSpeed) const {
        switch (part.mode()) {
            case Mode::Held: return lead.speedAt(part.elapsed);
            case Mode::Rejoin: return drawingSpeed * scale + lead.speedAt(part.elapsed);
            case Mode::Settle: return drawingSpeed + lead.speedAt(part.elapsed);
            default: return drawingSpeed;
        }
    }
    // Where the command stays once its glide is over (Held).
    bool gliding(const Part &part) const {
        return part.mode() != Mode::Drawing && !lead.over(part.elapsed);
    }

    // The drawing's clock went on by `cycles` in `seconds`. A pause that the
    // drawing makes exactly at its turn still belongs to the way out.
    void advance(Part &part, double cycles, double seconds) const {
        constexpr double edge = 1e-9;
        Mode mode = part.mode();
        if (mode == Mode::Drawing) return;
        part.elapsed = std::min(part.elapsed + static_cast<float>(seconds), lead.seconds);
        if (mode != Mode::Settle) part.left -= cycles;
        if (mode == Mode::Held && part.left < -edge) {
            mode = Mode::Rejoin;
            part.left += back;
        }
        if (mode == Mode::Rejoin && part.left <= edge) {
            mode = Mode::Settle;
            part.left = 0;
        }
        if (mode == Mode::Settle && lead.over(part.elapsed)) {
            mode = Mode::Drawing;
            part.elapsed = 0;
        }
        part.key = Part::keyOf(number, mode);
    }
};

struct Tuning {
    // The command stops in this time when the carriage is held (the other
    // modes brake their stroke within the same 40 ms).
    float brakeSeconds = 0.040f;
    float leastGlideSeconds = 0.040f;
    // The pulses the motor already has, and the planned rows that are kept in
    // front of a new plan: together the time from a decision to the first
    // pulse that follows it.
    float queuedSeconds = 0.014f;
    float keptSeconds = 0.008f;
    // The next reading comes this much later.
    float decisionSeconds = 0.025f;
    // Once the lead was taken out for a turn, it stays out unless the turn
    // is that much further away again (a pause, a lower speed).
    float stayEasedSeconds = 0.25f;
    // A drawing that turned before the hold was seen: from this lead on the
    // way back is scaled as well.
    float lateLeadMm = 1.0f;
    // Catching up on the way out: at most this much faster than the drawing.
    float catchUp = 1.25f;
    // Taking the lead out is not bound to the pace of a very slow drawing.
    float leastPaceMmS = 25.0f;
    // Shares of the acceleration a drawing may use: alone, and on top of a
    // piece of the drawing.
    float aloneShare = 0.6f;
    float addedShare = 0.4f;
    held_stroke::Tuning held{};
};
inline constexpr Tuning defaults{};

// The moment a plan starts from: a cursor of the row buffer.
struct Start {
    double phase = 0;
    double drawing = 0, drawingSpeed = 0;  // the drawing's height and speed there
    double height = 0, speed = 0;          // the command's
};

struct Machine {
    double span = 0;          // of the window, steps
    double stepsPerMm = 0;
    double peak = 0;          // the drawing's own top speed at the speed that is set
    double speed = 0;         // the speed that is set
    double acceleration = 0;

    Pace pace(double share, const Tuning &tuning) const {
        return {std::max(peak, double(tuning.leastPaceMmS) * stepsPerMm), share * acceleration};
    }
};

// Wait at `held`, for as long as the drawing is further out. False when the
// drawing has no way back from there (it never is below).
inline bool wait(Plan &plan, uint32_t number, const Start &start, double held, double least,
                 const drawn_pattern::Waveform &curve, const Machine &machine, const Tuning &tuning = defaults) {
    if (!(machine.span > 0)) return false;
    // One step above the lowest point there is always a way back.
    held = std::max(held, curve.lowest() * machine.span + 1);
    const auto back = curve.wayBack(start.phase, held / machine.span);
    if (!back.found) return false;
    const double top = back.top * machine.span, meet = back.bottom * machine.span;
    held = std::min(held, top);
    if (!(held > meet)) return false;
    plan = {};
    plan.number = number;
    plan.held = held;
    plan.meet = meet;
    plan.scale = (held - meet) / (top - meet);
    if (back.turn > 0) {
        plan.mode = Mode::Held;
        plan.left = back.turn;
        plan.back = back.rest - back.turn;
        plan.lead = glide(start.height - held, start.speed, least, machine.pace(tuning.aloneShare, tuning));
    } else {
        plan.mode = Mode::Rejoin;
        plan.left = back.rest;
        plan.lead = glide(start.height - held, start.speed - plan.scale * start.drawingSpeed, least,
                          machine.pace(tuning.addedShare, tuning));
    }
    return true;
}

// Stop as quickly as the other modes end a stroke, and wait there. Never past
// the top of this way out.
inline bool brake(Plan &plan, uint32_t number, const Start &start, const drawn_pattern::Waveform &curve,
                  const Machine &machine, const Tuning &tuning = defaults) {
    const auto way = curve.wayOut(start.phase);
    const double room = std::max(0., way.top * machine.span - start.height);
    const double speed = std::max(0., start.speed);
    const double distance = std::min(speed * tuning.brakeSeconds / 2, room);
    if (!wait(plan, number, start, start.height + distance, 0, curve, machine, tuning)) return false;
    if (plan.mode != Mode::Held) return true;  // the drawing is on its way back already
    // Evenly to rest over that distance.
    plan.lead = {start.height - plan.held, start.speed,
                 speed > 0 && distance > 0 ? static_cast<float>(2 * distance / speed) : 0.0f};
    return true;
}

// Free again before the turn: the rest of the drawing's way out, stretched so
// that it starts at the command and ends at the drawing's own top. False when
// that would be too fast, or there is no time for it.
inline bool join(Plan &plan, uint32_t number, const Start &start, double turnSeconds,
                 const drawn_pattern::Waveform &curve, const Machine &machine, const Tuning &tuning = defaults) {
    const auto way = curve.wayOut(start.phase);
    const double top = way.top * machine.span;
    if (!way.out || !(top - start.drawing > 0) || !(start.height <= start.drawing)) return false;
    const double scale = (top - start.height) / (top - start.drawing);
    double most = tuning.catchUp;
    if (machine.peak > 0) most = std::min(most, machine.speed / machine.peak);
    if (scale > std::max(1.0, most)) return false;
    Glide lead = glide(0, start.speed - scale * start.drawingSpeed, tuning.leastGlideSeconds,
                       machine.pace(tuning.addedShare, tuning));
    if (!(lead.seconds < turnSeconds)) return false;
    plan = {};
    plan.number = number;
    plan.mode = Mode::Rejoin;
    plan.left = way.turn;
    plan.meet = top;
    plan.scale = scale;
    plan.lead = lead;
    return true;
}

// Rows were thrown away and nothing is known any more but where the command
// is: back to the drawing from there, gently.
inline Plan settle(uint32_t number, double height, double drawing, const Machine &machine, const Tuning &tuning = defaults) {
    Plan plan;
    plan.number = number;
    plan.mode = Mode::Settle;
    plan.lead = glide(height - drawing, 0, tuning.leastGlideSeconds, machine.pace(tuning.addedShare, tuning));
    return plan;
}

// What the motor reports, once per turn of the task that plays the drawing.
struct Load {
    bool limited = false;  // a Force Limit is set
    bool yield = false;    // the carriage is held, or the ceiling was passed, on its way out
    bool waits = false;    // with that: it is held at the motor's own cap
    held_stroke::Carriage carriage;
};

// The drawing and the command at the last row the motor took.
struct Moment {
    Mode mode = Mode::Drawing;
    bool zero = false;      // Speed zero or a Stop: the clock comes to rest
    bool out = false;       // the drawing is on its way out
    double waySeconds = 0;  // how long this way out takes in all, 0 when not known
    double drawing = 0;
    double height = 0, speed = 0;
    double held = 0;        // Held: where the command stays once its glide is over
};

enum class Step : uint8_t {
    None,
    Brake,  // stop here and wait
    Wait,   // go to `held` in at least `seconds` and wait there
    Join,   // catch up with the drawing; if that is not possible, Wait
};
struct Choice {
    Step step = Step::None;
    double held = 0, seconds = 0;
    explicit operator bool() const { return step != Step::None; }
};

// Watches one play and says when its plan has to change. Call it once per new
// reading, for every yield, and when Speed goes to zero.
class Watch {
  public:
    explicit Watch(const Tuning &tuning = defaults) : tuning_(tuning), slowed_(tuning.held) {}

    // `turnWithin(horizon)`: seconds until the drawing turns, or `horizon`
    // when that is later. It is only asked when it matters.
    template <class Turn>
    Choice choose(const Moment &now, const Load &load, const Machine &machine, const Turn &turnWithin) {
        const double mm = machine.stepsPerMm;
        const auto &carriage = load.carriage;
        const bool known = carriage.known && std::isfinite(carriage.steps) && mm > 0;
        if (now.mode == Mode::Held) {
            peak_ = 0;
            slowed_.reset();
            return whileHeld(now, load, machine, known, turnWithin);
        }
        eased_ = false;
        const double lead = known ? now.height - carriage.steps : 0;
        if (!now.out) {
            peak_ = 0;
            slowed_.reset();
            // Seen too late: the drawing is on its way back already and would
            // pick the carriage up at speed.
            if (now.mode != Mode::Rejoin && known && carriage.pressing && lead > tuning_.lateLeadMm * mm)
                return ease(now, carriage, machine, tuning_.held.restLeadMm);
            return {};
        }
        peak_ = std::max(peak_, now.speed);
        const bool slowed = slowed_.sample(carriage, static_cast<float>(now.speed), static_cast<float>(peak_),
                                           static_cast<float>(mm));
        // The current passed the ceiling and no cap in the motor holds the
        // push there: wait where the carriage was then. The last row is ahead
        // of it by the pulses that are queued and by the reading's age.
        if (load.yield && !(load.waits && known))
            return {Step::Wait,
                    now.height - std::max(0., now.speed) * (tuning_.queuedSeconds + tuning_.held.readingAgeSeconds),
                    tuning_.leastGlideSeconds};
        if (!load.yield && !(known && (carriage.pressing || slowed))) return {};
        const Choice toCarriage = ease(now, carriage, machine, tuning_.held.restLeadMm);
        if (load.yield) {
            const double needed = toCarriage.seconds + tuning_.brakeSeconds + margin();
            if (!now.zero && !(turnWithin(needed) < needed)) return {Step::Brake, 0, 0};
            return toCarriage;
        }
        // Too little for a hold, or only slowed: the lead comes out before
        // the turn, as after a hold.
        if (!(lead > (tuning_.held.restLeadMm + 0.25) * mm)) return {};
        const double needed = toCarriage.seconds + margin();
        if (now.zero || turnWithin(needed) < needed) return toCarriage;
        return {};
    }

  private:
    const Tuning &tuning_;
    held_stroke::Slowed slowed_;
    double peak_ = 0;     // the command's top speed on this way out
    bool eased_ = false;  // the lead was taken out for the turn ahead

    double margin() const { return tuning_.decisionSeconds + tuning_.keptSeconds; }
    // From the time of a reading to the first pulse that follows it.
    double latency() const {
        return tuning_.held.readingAgeSeconds + tuning_.keptSeconds + tuning_.queuedSeconds;
    }

    // Back to `leadMm` ahead of the carriage, or of where it will be when it
    // still creeps out.
    Choice ease(const Moment &now, const held_stroke::Carriage &carriage, const Machine &machine,
                double leadMm) const {
        const double creep = creeping(carriage);
        const double least = held_stroke::unwindSeconds(static_cast<float>(now.waySeconds), tuning_.held);
        const Pace pace = machine.pace(tuning_.aloneShare, tuning_);
        Choice choice{Step::Wait, now.height, least};
        for (int pass = 0; pass < 2; ++pass) {
            choice.held = std::min(now.height, std::ceil(carriage.steps + creep * (latency() + choice.seconds) +
                                                         leadMm * machine.stepsPerMm));
            choice.seconds = glideSeconds(now.height - choice.held, now.speed, least, pace);
        }
        return choice;
    }

    static double creeping(const held_stroke::Carriage &carriage) {
        return std::isfinite(carriage.stepsPerSecond) && carriage.stepsPerSecond > 0 ? carriage.stepsPerSecond : 0;
    }

    template <class Turn>
    Choice whileHeld(const Moment &now, const Load &load, const Machine &machine, bool known,
                     const Turn &turnWithin) {
        const double mm = machine.stepsPerMm;
        const auto &carriage = load.carriage;
        const Choice toCarriage = known ? ease(now, carriage, machine, tuning_.held.restLeadMm) : Choice{};
        const double needed = margin() + (eased_ ? tuning_.stayEasedSeconds : 0) +
                              (known ? toCarriage.seconds
                                     : held_stroke::unwindSeconds(static_cast<float>(now.waySeconds), tuning_.held));
        // The carriage does not push while the drawing is on its way back,
        // stands at Speed zero or is about to turn.
        if (now.zero || !now.out || turnWithin(needed) < needed) {
            eased_ = now.zero || now.out;
            if (known && now.held - toCarriage.held > tuning_.held.retargetMm * mm) return toCarriage;
            return {};
        }
        eased_ = false;
        // The limit was switched off while the carriage waited.
        if (!load.limited) return {Step::Join, now.drawing, tuning_.leastGlideSeconds};
        if (!known) return {};
        const double ahead = carriage.steps + creeping(carriage) * latency();
        const double lead = now.held - ahead;
        if (!(lead < tuning_.held.followBelowMm * mm)) {
            // It ran on while it stopped.
            if (carriage.pressing && lead > (tuning_.held.followLeadMm + tuning_.held.retargetMm) * mm)
                return ease(now, carriage, machine, tuning_.held.followLeadMm);
            return {};
        }
        // It gave way: on out with it. A carriage that is not held any more
        // goes back to the drawing.
        const double held = std::min(std::floor(ahead + tuning_.held.followLeadMm * mm + 0.5), now.drawing);
        if (!carriage.pressing) return {Step::Join, held, tuning_.leastGlideSeconds};
        if (!(held >= now.held + 1)) return {};
        return {Step::Wait, held, tuning_.leastGlideSeconds};
    }
};

// The plan a choice leads to, from the row it takes effect at. False when
// nothing has to change.
inline bool planFor(Plan &plan, uint32_t number, const Choice &choice, const Start &start, bool held, double heldAt,
                    double turnSeconds, const drawn_pattern::Waveform &curve, const Machine &machine,
                    const Tuning &tuning = defaults) {
    switch (choice.step) {
        case Step::Brake: return brake(plan, number, start, curve, machine, tuning);
        case Step::Join:
            if (join(plan, number, start, turnSeconds, curve, machine, tuning)) return true;
            // Behind the drawing by too much to catch up: further out at the
            // pace of the drawing, and never past it.
            if (held && !(std::min(choice.held, start.drawing) >= heldAt + 1)) return false;
            return wait(plan, number, start, std::min(choice.held, start.drawing), choice.seconds, curve, machine,
                        tuning);
        case Step::Wait: {
            if (!wait(plan, number, start, choice.held, choice.seconds, curve, machine, tuning)) return false;
            // A turn that would lead past the drawing's own top is a stop first.
            const auto way = curve.wayOut(start.phase);
            const double limit = std::max(way.top * machine.span, start.height) + 0.5;
            if (plan.mode == Mode::Held && start.speed > 0 && plan.held + plan.lead.furthest() > limit)
                return brake(plan, number, start, curve, machine, tuning);
            return true;
        }
        default: return false;
    }
}

}  // namespace drawn_hold
