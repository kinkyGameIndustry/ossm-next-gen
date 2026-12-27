//! What the machine does about WiFi, and what it does next when a remote
//! asks for something or a network does (not) work. Only decisions: the
//! firmware's network tasks carry them out.
//!
//! New settings are a trial. They are stored once they work, so the flash
//! always holds a choice that worked, and a power cut brings that one back.

use modes::machine::LinkRequest;

use crate::provisioning::WifiMode;
use crate::wifi_record::{Network, WifiChoice};

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Doing {
    /// Without WiFi, by choice
    Direct,
    /// Without WiFi for a moment, to take new settings over Bluetooth
    Setup,
    /// Trying new settings
    Trial(Network),
    /// Using (or trying to reach) the stored network
    Home,
}

/// What follows from an event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Next {
    /// Go on as before
    Stay,
    /// Do what [`Plan::doing`] says now, also when that is the same again
    Go,
    /// The same, and store [`Plan::stored`]
    StoreAndGo,
    /// Restart into the setup: Bluetooth is off, and can not be started next
    /// to a working home WiFi
    RestartIntoSetup,
}

pub struct Plan {
    stored: WifiChoice,
    doing: Doing,
}

impl Plan {
    /// `setup`: this start is one from [`Next::RestartIntoSetup`].
    pub fn new(stored: WifiChoice, setup: bool) -> Self {
        let doing = match stored.home() {
            false => Doing::Direct,
            true if setup => Doing::Setup,
            true => Doing::Home,
        };
        Self { stored, doing }
    }

    pub fn doing(&self) -> &Doing {
        &self.doing
    }

    pub fn stored(&self) -> &WifiChoice {
        &self.stored
    }

    /// The network it tries, uses or remembers.
    pub fn network(&self) -> Option<&Network> {
        match &self.doing {
            Doing::Trial(network) => Some(network),
            _ => self.stored.network(),
        }
    }

    /// Whether it wants to be on a WiFi network now.
    pub fn wants_wifi(&self) -> bool {
        matches!(self.doing, Doing::Trial(_) | Doing::Home)
    }

    /// New settings from a remote. `reachable`: not known to be out of reach.
    pub fn settings(&mut self, mode: WifiMode, reachable: bool) -> Next {
        let WifiMode::Home { ssid, password } = mode else {
            // A remote that wants no WiFi says nothing about the network
            return self.request(LinkRequest::Direct, true);
        };
        let network = Network { ssid, password };
        if self.doing == Doing::Home && self.stored.in_use() == Some(&network) {
            // Out of reach: try it now, not at the next retry
            return if reachable { Next::Stay } else { Next::Go };
        }
        self.doing = Doing::Trial(network);
        Next::Go
    }

    /// `bluetooth`: it is on.
    pub fn request(&mut self, request: LinkRequest, bluetooth: bool) -> Next {
        match request {
            LinkRequest::Setup => match self.doing {
                Doing::Home if bluetooth => {
                    self.doing = Doing::Setup;
                    Next::Go
                }
                Doing::Home => Next::RestartIntoSetup,
                Doing::Direct | Doing::Setup | Doing::Trial(_) => Next::Stay,
            },
            // The new key is read at the start, and by the remote over Bluetooth
            LinkRequest::NewKey => Next::RestartIntoSetup,
            LinkRequest::Direct => self.choose(self.stored.direct()),
            LinkRequest::Forget => self.choose(WifiChoice::default()),
            LinkRequest::Home => match self.stored.back_home() {
                None if matches!(self.doing, Doing::Trial(_)) => {
                    // Ends the trial; there is nothing else to go back to
                    self.doing = Doing::Direct;
                    Next::Go
                }
                None => Next::Stay,
                Some(home) => self.choose(home),
            },
        }
    }

    fn choose(&mut self, choice: WifiChoice) -> Next {
        self.doing = if choice.home() { Doing::Home } else { Doing::Direct };
        if choice == self.stored {
            return Next::Go;
        }
        self.stored = choice;
        Next::StoreAndGo
    }

    /// The network of the trial works: it has an address.
    pub fn trial_worked(&mut self) -> Next {
        let Doing::Trial(network) = &self.doing else { return Next::Stay };
        let Network { ssid, password } = network.clone();
        self.choose(WifiMode::Home { ssid, password }.into())
    }

    /// It does not: back to before. A remote can send other settings right
    /// away, so not to the home WiFi yet, where Bluetooth disturbs.
    pub fn trial_failed(&mut self) -> Next {
        if !matches!(self.doing, Doing::Trial(_)) {
            return Next::Stay;
        }
        self.doing = if self.stored.home() { Doing::Setup } else { Doing::Direct };
        Next::Go
    }

    /// No remote sent settings that work.
    pub fn setup_over(&mut self) -> Next {
        if self.doing != Doing::Setup {
            return Next::Stay;
        }
        self.doing = Doing::Home;
        Next::Go
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;

    fn wifi(ssid: &str) -> WifiMode {
        WifiMode::Home { ssid: ssid.try_into().unwrap(), password: "secret123".try_into().unwrap() }
    }

    fn network(ssid: &str) -> Network {
        WifiChoice::from(wifi(ssid)).network().unwrap().clone()
    }

    #[test]
    fn the_first_network() {
        let mut plan = Plan::new(WifiChoice::default(), false);
        assert_eq!((plan.doing(), plan.network(), plan.wants_wifi()), (&Doing::Direct, None, false));
        // Bluetooth is on already
        assert_eq!(plan.request(LinkRequest::Setup, true), Next::Stay);
        assert_eq!(plan.settings(wifi("New"), true), Next::Go);
        assert_eq!(plan.doing(), &Doing::Trial(network("New")));
        assert_eq!((plan.network(), plan.wants_wifi()), (Some(&network("New")), true));
        assert_eq!(plan.stored(), &WifiChoice::default(), "not stored before it works");
        assert_eq!(plan.trial_worked(), Next::StoreAndGo);
        assert_eq!((plan.doing(), plan.stored()), (&Doing::Home, &wifi("New").into()));
    }

    #[test]
    fn a_first_network_that_does_not_work() {
        let mut plan = Plan::new(WifiChoice::default(), false);
        plan.settings(wifi("Far"), true);
        assert_eq!(plan.trial_failed(), Next::Go);
        assert_eq!((plan.doing(), plan.stored()), (&Doing::Direct, &WifiChoice::default()));
        assert_eq!(plan.network(), None);
    }

    #[test]
    fn another_network_while_the_old_one_works() {
        let old: WifiChoice = wifi("Old").into();
        let mut plan = Plan::new(old.clone(), false);
        assert_eq!(plan.doing(), &Doing::Home);
        assert_eq!(plan.request(LinkRequest::Setup, false), Next::RestartIntoSetup);

        assert_eq!(plan.request(LinkRequest::NewKey, true), Next::RestartIntoSetup);

        let mut plan = Plan::new(old.clone(), true);
        assert_eq!((plan.doing(), plan.wants_wifi()), (&Doing::Setup, false));
        assert_eq!(plan.network(), Some(&network("Old")));
        assert_eq!(plan.request(LinkRequest::Setup, true), Next::Stay);
        plan.settings(wifi("Wrong"), true);
        assert_eq!(plan.trial_failed(), Next::Go);
        assert_eq!((plan.doing(), plan.stored()), (&Doing::Setup, &old));
        plan.settings(wifi("New"), true);
        assert_eq!(plan.trial_worked(), Next::StoreAndGo);
        assert_eq!(plan.stored(), &wifi("New").into());
    }

    #[test]
    fn a_setup_that_nobody_finishes_goes_back() {
        for end in [Plan::setup_over, |plan: &mut Plan| plan.request(LinkRequest::Home, true)] {
            let mut plan = Plan::new(wifi("Old").into(), true);
            assert_eq!(end(&mut plan), Next::Go);
            assert_eq!((plan.doing(), plan.stored()), (&Doing::Home, &wifi("Old").into()));
        }
        // The time is over just when something else happened
        let mut plan = Plan::new(wifi("Old").into(), false);
        assert_eq!(plan.setup_over(), Next::Stay);
    }

    #[test]
    fn cancelling_a_trial() {
        let mut plan = Plan::new(wifi("Old").into(), true);
        plan.settings(wifi("New"), true);
        assert_eq!(plan.request(LinkRequest::Home, true), Next::Go);
        assert_eq!((plan.doing(), plan.stored()), (&Doing::Home, &wifi("Old").into()));

        let mut plan = Plan::new(WifiChoice::default(), false);
        plan.settings(wifi("New"), true);
        assert_eq!(plan.request(LinkRequest::Home, true), Next::Go);
        assert_eq!(plan.doing(), &Doing::Direct);

        // A late end of the trial changes nothing
        assert_eq!(plan.trial_worked(), Next::Stay);
        assert_eq!(plan.stored(), &WifiChoice::default());
    }

    #[test]
    fn direct_and_back() {
        let home: WifiChoice = wifi("Home").into();
        let mut plan = Plan::new(home.clone(), false);
        assert_eq!(plan.request(LinkRequest::Direct, false), Next::StoreAndGo);
        assert_eq!((plan.doing(), plan.stored()), (&Doing::Direct, &home.direct()));
        assert_eq!(plan.network(), Some(&network("Home")));
        // A restart keeps it so
        let mut plan = Plan::new(plan.stored().clone(), false);
        assert_eq!(plan.doing(), &Doing::Direct);
        assert_eq!(plan.request(LinkRequest::Home, true), Next::StoreAndGo);
        assert_eq!((plan.doing(), plan.stored()), (&Doing::Home, &home));
        // An older remote says it over Bluetooth
        assert_eq!(plan.settings(WifiMode::Direct, true), Next::StoreAndGo);
        assert_eq!(plan.stored(), &home.direct());

        assert_eq!(plan.request(LinkRequest::Forget, true), Next::StoreAndGo);
        assert_eq!(plan.network(), None);
        assert_eq!(plan.request(LinkRequest::Home, true), Next::Stay);
    }

    #[test]
    fn the_router_is_gone() {
        let mut plan = Plan::new(wifi("Home").into(), false);
        // The same network again: only when it does not work
        assert_eq!(plan.settings(wifi("Home"), true), Next::Stay);
        assert_eq!(plan.settings(wifi("Home"), false), Next::Go);
        assert_eq!(plan.doing(), &Doing::Home);
        // Bluetooth is on by then: no restart needed
        assert_eq!(plan.request(LinkRequest::Setup, true), Next::Go);
        assert_eq!(plan.doing(), &Doing::Setup);
    }

    /// Whatever happens, in any order: only a network that worked is stored,
    /// and only what a remote asked for changes the choice.
    #[test]
    fn a_trial_never_ends_up_in_the_flash() {
        type Event = fn(&mut Plan) -> Next;
        let events: [Event; 8] = [
            |p| p.settings(wifi("Bad"), true),
            |p| p.settings(wifi("Bad"), false),
            |p| p.request(LinkRequest::Setup, true),
            |p| p.request(LinkRequest::Direct, true),
            |p| p.request(LinkRequest::Home, true),
            |p| p.trial_failed(),
            |p| p.setup_over(),
            |p| p.request(LinkRequest::Setup, false),
        ];
        for start in [WifiChoice::default(), wifi("Good").into(), WifiChoice::from(wifi("Good")).direct()] {
            for order in 0..8usize.pow(5) {
                let mut plan = Plan::new(start.clone(), false);
                let steps: Vec<_> = (0..5).map(|i| order / 8usize.pow(i) % 8).collect();
                for &step in &steps {
                    let before = plan.stored().clone();
                    let next = events[step](&mut plan);
                    assert_eq!(plan.stored().network(), start.network(), "{steps:?}");
                    assert_eq!(next == Next::StoreAndGo, *plan.stored() != before, "{steps:?}");
                    // It never waits for a network it does not have
                    assert!(plan.doing() != &Doing::Home || plan.stored().in_use().is_some(), "{steps:?}");
                    assert!(plan.doing() != &Doing::Setup || plan.stored().home(), "{steps:?}");
                }
            }
        }
    }
}
