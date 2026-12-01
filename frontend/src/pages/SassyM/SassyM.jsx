import { useCallback, useEffect, useRef, useState } from "react";
import { Link, Navigate, useParams } from "react-router-dom";
import { useApiClient } from "../../context/ApiClientContext";
import { useRobotPairing } from "../../context/RobotPairingContext";
import { PairRobotCard } from "../PairRobotCard";
import { getSession, signInSession, signOut } from "../../utils/auth";
import "./sassy-m.css";

const root = "/api/sassy-m";
const payload = (method, value) => ({ method, body: JSON.stringify(value) });

function Robot({ gesture = "" }) {
  return <div className="sm-robot" aria-hidden="true">
    <div className={`sm-face ${gesture}`}><i /><i /><span /></div>
    <div className="sm-stand" />
  </div>;
}

function QuestionPanel({ officeId, sessionId, kioskLink }) {
  const api = useApiClient();
  const endpoint = `${root}/office/${officeId}`;
  const [question, setQuestion] = useState("");
  const [conversation, setConversation] = useState([]);
  const [thinking, setThinking] = useState(false);
  const [sending, setSending] = useState(false);
  const [error, setError] = useState("");
  const [messageStatus, setMessageStatus] = useState("");
  const [voiceStatus, setVoiceStatus] = useState("");
  const [speechCommand, setSpeechCommand] = useState(null);
  const [listening, setListening] = useState(false);
  const [handsFree, setHandsFree] = useState(false);
  const speechInProgress = useRef(false);
  const handsFreeRoute = kioskLink ? `${root}/hands-free/${kioskLink}` : null;
  const recognition = useRef(null);
  const SpeechRecognition = window.SpeechRecognition || window.webkitSpeechRecognition;

  useEffect(() => () => recognition.current?.abort(), []);

  useEffect(() => {
    if (!speechCommand) return;
    let active = true;
    let timer;
    const deadline = Date.now() + 57_000;
    async function poll() {
      try {
        const statusRoute = handsFreeRoute
          ? `${handsFreeRoute}/speech/${speechCommand}` : `${root}/motion/${speechCommand}`;
        const { state } = await api.request(statusRoute);
        if (!active) return;
        if (["queued", "delivered"].includes(state) && Date.now() < deadline) {
          timer = window.setTimeout(poll, 700);
          return;
        }
        setVoiceStatus(state === "started" ? "M finished speaking." : "M did not confirm speech.");
      } catch {
        if (active) setVoiceStatus("M did not confirm the speech request.");
      }
      if (active) setSpeechCommand(null);
    }
    poll();
    return () => { active = false; window.clearTimeout(timer); };
  }, [api, handsFreeRoute, speechCommand]);

  function dictate() {
    if (!SpeechRecognition || recognition.current) return;
    const mic = new SpeechRecognition();
    recognition.current = mic;
    mic.lang = "en-US";
    mic.onresult = event => {
      setQuestion(event.results[0][0].transcript.slice(0, 500));
      setVoiceStatus("Question transcribed. Review it, then click Ask M.");
    };
    mic.onerror = () => setVoiceStatus("Could not capture speech. Check microphone access or type your question.");
    mic.onend = () => { recognition.current = null; setListening(false); };
    try {
      setListening(true);
      setVoiceStatus("Listening…");
      mic.start();
    } catch {
      recognition.current = null;
      setListening(false);
      setVoiceStatus("The microphone could not start. Type your question to continue.");
    }
  }

  const submitQuestion = useCallback(async (value) => {
    const text = value.trim().slice(0, 500);
    if (!text) return;
    setThinking(true);
    setError("");
    setVoiceStatus("");
    try {
      const route = handsFreeRoute ? handsFreeRoute + "/ask"
        : sessionId ? `${root}/answer/${sessionId}` : endpoint + "/ask";
      const { answer, speechQueued, commandId } = await api.request(route, payload("POST", { text }));
      if (speechQueued) {
        setVoiceStatus("M is answering…");
        setSpeechCommand(commandId);
      } else if (handsFreeRoute || sessionId) {
        setVoiceStatus("Answer is ready. M is unavailable or already playing a command.");
      }
      setConversation(items => [...items.slice(-9), { text, answer }]);
      setQuestion("");
    } catch (err) {
      if (handsFreeRoute && /HTTP 404/.test(err.message)) {
        setHandsFree(false);
        setError("This hands-free link expired. Open a new one from the dashboard.");
      } else {
        setError("The assistant is unavailable. Try again in a moment.");
      }
    } finally {
      setThinking(false);
    }
  }, [api, endpoint, handsFreeRoute, sessionId]);

  useEffect(() => {
    if (!handsFree || !SpeechRecognition || thinking || speechCommand) return;
    let available = true;
    let timer;
    let mic;
    function start() {
      if (!available) return;
      mic = new SpeechRecognition();
      mic.lang = "en-US";
      mic.continuous = false;
      mic.onspeechstart = () => { speechInProgress.current = true; };
      mic.onstart = () => {
        if (!available) return;
        setListening(true);
        setVoiceStatus("Listening · Ask M a question");
      };
      mic.onresult = event => {
        if (!available) return;
        const transcript = event.results[0][0].transcript.trim();
        if (!transcript) return;
        available = false;
        setListening(false);
        mic.stop();
        submitQuestion(transcript);
      };
      mic.onerror = event => {
        if (!available || ["no-speech", "aborted"].includes(event.error)) return;
        available = false;
        setHandsFree(false);
        setVoiceStatus("Voice input stopped. Check microphone access, then start it again.");
      };
      mic.onend = () => {
        speechInProgress.current = false;
        if (available) timer = window.setTimeout(start, 450);
      };
      try {
        mic.start();
      } catch {
        setHandsFree(false);
        setVoiceStatus("The microphone could not start.");
      }
    }
    start();
    return () => {
      available = false;
      speechInProgress.current = false;
      setListening(false);
      window.clearTimeout(timer);
      mic?.abort();
    };
  }, [handsFree, SpeechRecognition, speechCommand, submitQuestion, thinking]);

  useEffect(() => {
    if (!handsFreeRoute || !handsFree || thinking || speechCommand) return;
    const timer = window.setInterval(() => {
      if (speechInProgress.current) return;
      api.request(handsFreeRoute + "/idle", { method: "POST" }).catch(err => {
        if (/HTTP 404/.test(err.message)) {
          setHandsFree(false);
          setVoiceStatus("This hands-free link expired. Open a new one from the dashboard.");
        }
      });
    }, 24_000);
    return () => window.clearInterval(timer);
  }, [api, handsFree, handsFreeRoute, thinking, speechCommand]);

  function toggleHandsFree() {
    setVoiceStatus(handsFree ? "Microphone paused." : "Starting the microphone…");
    setHandsFree(!handsFree);
  }

  async function leaveMessage(event) {
    event.preventDefault();
    const form = event.currentTarget;
    const fields = new FormData(form);
    const text = fields.get("text").trim();
    const replyTo = fields.get("replyTo").trim();
    if (!text || sending) return;
    setSending(true);
    setMessageStatus("");
    try {
      await api.request(endpoint + "/messages", payload("POST", { text, replyTo: replyTo || null }));
      form.reset();
      setMessageStatus("Message saved for the professor.");
    } catch {
      setMessageStatus("Your message could not be saved. Try again.");
    } finally {
      setSending(false);
    }
  }

  return <section className="sm-card">
    <h2>Ask Sassy M</h2>
    <p>Ask about office hours, where to go, or how to reach the professor.</p>
    <div className="sm-conversation" role="log" aria-label="Conversation">
      <p className="sm-bubble">Hi, I’m M. What can I help you with?</p>
      {conversation.map(({ text, answer }, index) => <div key={index}>
        <p className="sm-bubble sm-student">{text}</p>
        <p className="sm-bubble">{answer}</p>
      </div>)}
    </div>
    {handsFreeRoute && <div className="sm-actions">
      <button type="button" onClick={toggleHandsFree} disabled={!SpeechRecognition}>
        {handsFree ? "Pause microphone" : "Start hands-free listening"}
      </button>
    </div>}
    <form onSubmit={event => { event.preventDefault(); submitQuestion(question); }} className="sm-form">
      <label>Student question<input required maxLength={500} value={question}
        onChange={event => setQuestion(event.target.value)} placeholder="When are office hours?" /></label>
      <div className="sm-actions">
        <button disabled={thinking || listening || Boolean(speechCommand) || !question.trim()}>{thinking ? "Thinking…" : "Ask M"}</button>
        {!handsFreeRoute && <button type="button" className="sm-secondary" onClick={dictate}
          disabled={!SpeechRecognition || listening || thinking}>{listening ? "Listening…" : "Use microphone"}</button>}
      </div>
    </form>
    {error && <p role="alert">{error}</p>}
    <p role="status">{voiceStatus || (!SpeechRecognition ? "Voice input needs a browser with speech recognition." : "")}</p>
    <details className="sm-details">
      <summary>Leave a message for the professor</summary>
      <form onSubmit={leaveMessage} className="sm-form">
        <label>Message<textarea name="text" required maxLength={1000} rows={3} /></label>
        <label>Email for a reply (optional)<input type="email" name="replyTo" maxLength={254} /></label>
        <button disabled={sending}>{sending ? "Saving…" : "Leave message"}</button>
      </form>
      <p role="status">{messageStatus}</p>
    </details>
  </section>;
}

function RobotMicrophonePanel() {
  const api = useApiClient();
  const { sessionId } = useRobotPairing();
  const [state, setState] = useState("off");
  const [status, setStatus] = useState("");
  const [busy, setBusy] = useState(false);
  const endpoint = root + "/kiosk/microphone";

  useEffect(() => {
    let active = true;
    async function read() {
      try {
        const current = await api.request(endpoint);
        if (active) setState(current.state);
      } catch {
        if (active) setStatus("Could not read M’s microphone status.");
      }
    }
    read();
    const timer = window.setInterval(read, 2200);
    return () => { active = false; window.clearInterval(timer); };
  }, [api, endpoint]);

  async function setEnabled(enabled) {
    setBusy(true);
    setStatus("");
    try {
      await api.request(enabled ? `${root}/kiosk/${sessionId}/microphone` : endpoint,
        { method: enabled ? "POST" : "DELETE" });
      setState(enabled ? "connecting" : "off");
    } catch {
      setStatus("Could not change microphone mode. Check M’s pairing and end any active lesson.");
    } finally {
      setBusy(false);
    }
  }

  const label = {
    off: "M’s microphone is off.",
    connecting: "Waiting for M’s microphone…",
    listening: "Listening on M · Speak directly to her.",
    answering: "M is answering. Her microphone is paused.",
    error: "M could not open her microphone or connect to speech recognition."
  };

  return <section className="sm-card">
    <h2>Hands-free on M</h2>
    <p>Students speak directly to M. You can close the browser after starting this mode.</p>
    <p>While listening is on, M sends microphone audio to Azure Speech to transcribe questions.</p>
    <p role="status">{status || label[state]}</p>
    <button type="button" disabled={busy || (state === "off" && !sessionId)}
      onClick={() => setEnabled(state === "off")}>
      {state === "off" ? "Start M’s microphone" : "Stop M’s microphone"}
    </button>
  </section>;
}

function SpeechPanel() {
  const api = useApiClient();
  const { sessionId } = useRobotPairing();
  const [samples, setSamples] = useState([]);
  const [sampleId, setSampleId] = useState("");
  const [sending, setSending] = useState(false);
  const [status, setStatus] = useState("");

  useEffect(() => {
    let active = true;
    api.getRsrSentenceManifest().then(items => {
      if (!active) return;
      setSamples(items);
      if (items.length) setSampleId(String(items[0].id));
    }).catch(() => {
      if (active) setStatus("Speech samples could not be loaded.");
    });
    return () => { active = false; };
  }, [api]);

  async function speak(event) {
    event.preventDefault();
    setSending(true);
    setStatus("");
    try {
      const { robotIds } = await api.getSessionRobots(sessionId);
      if (robotIds.length !== 1) {
        setStatus("Pair one M robot before testing speech.");
        return;
      }
      await api.queueRsrSentence(robotIds[0], Number(sampleId));
      setStatus("Sample queued. Listen for it on M and watch her face.");
    } catch {
      setStatus("Could not queue speech. Check M’s pairing and connection.");
    } finally {
      setSending(false);
    }
  }

  return <section className="sm-card">
    <h2>Speech test</h2>
    <p>Play a sample through M’s speaker to check audio and lip sync.</p>
    <form className="sm-form" onSubmit={speak}>
      <label>Speech sample
        <select value={sampleId} onChange={event => setSampleId(event.target.value)} disabled={!samples.length}>
          {samples.map(sample => <option key={sample.id} value={sample.id}>{sample.text}</option>)}
        </select>
      </label>
      <button disabled={!sessionId || !sampleId || sending}>{sending ? "Queuing…" : "Speak on M"}</button>
    </form>
    <p role="status">{status || (!sessionId ? "Pair M before testing speech." : "")}</p>
  </section>;
}

function MotionPanel({ presets }) {
  const api = useApiClient();
  const { isPaired, sessionId } = useRobotPairing();
  const [pairOpen, setPairOpen] = useState(false);
  const [gesture, setGesture] = useState("");
  const [command, setCommand] = useState(null);
  const [starting, setStarting] = useState(false);
  const [status, setStatus] = useState("");
  const motionClasses = { "Small nod": "sm-nod", "Side-eye": "sm-side", "Curious look": "sm-curious", "Level head": "sm-level" };

  useEffect(() => {
    if (!command) return;
    let active = true;
    let timer;
    const deadline = Date.now() + 18_000;
    async function poll() {
      try {
        const { state } = await api.request(`${root}/motion/${command}`);
        if (!active) return;
        if (["queued", "delivered"].includes(state) && Date.now() < deadline) {
          timer = window.setTimeout(poll, 750);
          return;
        }
        setStatus(state === "started" ? "M started the motion." : "Playback could not be confirmed. Check M before trying again.");
      } catch {
        if (!active) return;
        setStatus("Playback could not be confirmed. Check M before trying again.");
      }
      setCommand(null);
    }
    poll();
    return () => { active = false; window.clearTimeout(timer); };
  }, [api, command]);

  async function play(name) {
    setStarting(true);
    setStatus("Waiting for M to start…");
    try {
      const { id } = await api.request(`${root}/motion/${sessionId}`, payload("POST", { name }));
      setCommand(id);
    } catch {
      setStatus("Could not request motion. Pair a playback-enabled M and end any active lesson.");
    } finally {
      setStarting(false);
    }
  }

  return <section className="sm-card">
    <div className="sm-section-title">
      <h2>Motor choreography</h2>
      <button className="sm-secondary" type="button" onClick={() => setPairOpen(!pairOpen)}>
        {isPaired ? "Manage pairing" : "Pair M"}
      </button>
    </div>
    {pairOpen && <PairRobotCard onCancel={() => setPairOpen(false)} onPaired={() => setPairOpen(false)}
      onUnpaired={() => setPairOpen(false)} />}
    <Robot gesture={gesture} />
    <ul className="sm-presets">{presets.map(name => <li key={name}>
      <strong>{name}</strong>
      <button className="sm-secondary" type="button" onClick={() => setGesture(motionClasses[name])}
        disabled={Boolean(gesture)} aria-label={`Preview ${name}`}>Preview</button>
      <button type="button" onClick={() => play(name)} disabled={!sessionId || starting || Boolean(command)}
        aria-label={`Play ${name} on M`}>Play on M</button>
    </li>)}</ul>
    {gesture && <MotionReset reset={setGesture} />}
    <p role="status">{status || (isPaired ? "Pairing saved in Bloom." : "Pair M to play a preset on the robot.")}</p>
    <details className="sm-details">
      <summary>Open the keyframe editor</summary>
      <p>Create a custom motion and export its timeline.</p>
      <iframe title="M keyframe editor" src="/m-keyframe-editor/index.html?embed=bloom" loading="lazy" />
    </details>
  </section>;
}

function MotionReset({ reset }) {
  useEffect(() => {
    const timer = window.setTimeout(() => reset(""), 2450);
    return () => window.clearTimeout(timer);
  }, [reset]);
  return null;
}

export function SassyMDashboard() {
  return getSession()?.mustChangePassword ? <Navigate to="/sassy-m/password" replace /> : <Dashboard />;
}

function Dashboard() {
  const api = useApiClient();
  const { sessionId } = useRobotPairing();
  const [dashboard, setDashboard] = useState(null);
  const [loadError, setLoadError] = useState("");
  const [notice, setNotice] = useState("");
  const [saving, setSaving] = useState(false);
  const [messages, setMessages] = useState([]);
  const [inboxStatus, setInboxStatus] = useState("");

  useEffect(() => {
    let active = true;
    api.request(root + "/dashboard").then(data => {
      if (!active) return;
      setDashboard(data);
      setMessages(data.messages);
    }).catch(() => {
      if (active) setLoadError("Sassy M could not load. Check your Bloom session and try again.");
    });
    return () => { active = false; };
  }, [api]);

  const change = (key, value) => {
    setDashboard(data => ({ ...data, [key]: value }));
    setNotice("");
  };

  async function save(event) {
    event.preventDefault();
    setSaving(true);
    const { sass, hours, location, contact } = dashboard;
    try {
      await api.request(root + "/settings", payload("PUT", { sass, hours, location, contact }));
      setNotice("Office settings saved.");
    } catch {
      setNotice("Office settings could not be saved.");
    } finally {
      setSaving(false);
    }
  }

  async function refreshInbox() {
    setInboxStatus("Refreshing…");
    try {
      const data = await api.request(root + "/dashboard");
      setMessages(data.messages);
      setInboxStatus("");
    } catch {
      setInboxStatus("Could not refresh the inbox.");
    }
  }

  async function dismiss(id) {
    if (!window.confirm("Delete this message from the Sassy M inbox?")) return;
    try {
      await api.request(`${root}/messages/${id}`, { method: "DELETE" });
      setMessages(items => items.filter(item => item.id !== id));
    } catch {
      setInboxStatus("Could not delete the message.");
    }
  }

  async function openHandsFree() {
    setNotice("");
    try {
      const { link } = await api.request(`${root}/kiosk/${sessionId}`, { method: "POST" });
      window.location.assign(`/sassy-m/office/${dashboard.id}#${link}`);
    } catch {
      setNotice("Could not open hands-free mode. Pair one playback-enabled M and end any active lesson.");
    }
  }

  if (!dashboard) return <p role="status">{loadError || "Loading Sassy M…"}</p>;

  return <main className="sm-shell">
    <header className="sm-hero">
      <div><h1>Sassy M</h1><p>The professor’s office assistant</p>
        <div className="sm-actions">
          <button type="button" className="sm-secondary" disabled={!sessionId} onClick={openHandsFree}>Open hands-free kiosk</button>
          <Link to={`/sassy-m/office/${dashboard.id}`} target="_blank" rel="noopener">Open student kiosk ↗</Link>
        </div>
      </div>
      <Robot />
    </header>
    <div className="sm-grid">
      <QuestionPanel officeId={dashboard.id} sessionId={sessionId} />
      <section className="sm-card">
        <h2>Office settings</h2>
        <form onSubmit={save} className="sm-form">
          <label htmlFor="sass">Sass level <output htmlFor="sass">{dashboard.sass}%</output></label>
          <input type="range" id="sass" min="0" max="100" value={dashboard.sass}
            onChange={event => change("sass", Number(event.target.value))} />
          <div className="sm-scale"><span>Straightforward</span><span>Extra sass</span></div>
          {[["hours", "Office hours"], ["location", "Office location"], ["contact", "How to reach the professor"]].map(([key, label]) =>
            <label key={key}>{label}<textarea rows={2} maxLength={500} value={dashboard[key]}
              onChange={event => change(key, event.target.value)} /></label>)}
          <button disabled={saving}>{saving ? "Saving…" : "Save settings"}</button>
        </form>
        <p role="status">{notice}</p>
      </section>
      <RobotMicrophonePanel />
      <SpeechPanel />
      <MotionPanel presets={dashboard.presets} />
      <section className="sm-card">
        <div className="sm-section-title"><h2>Student messages</h2>
          <button className="sm-secondary" type="button" onClick={refreshInbox}>Refresh</button></div>
        <p role="status">{inboxStatus || (!messages.length ? "No messages yet." : "")}</p>
        <ul className="sm-inbox">{messages.map(message => <li key={message.id}>
          <small>{new Date(message.createdAtUtc + (message.createdAtUtc.endsWith("Z") ? "" : "Z")).toLocaleString()}</small>
          <p>{message.text}</p>
          {message.replyTo && <a href={`mailto:${encodeURIComponent(message.replyTo)}`}>Reply by email</a>}
          <button className="sm-secondary" type="button" onClick={() => dismiss(message.id)}>Delete message</button>
        </li>)}</ul>
      </section>
    </div>
  </main>;
}

export function SassyMKiosk() {
  const { officeId } = useParams();
  const [visit, setVisit] = useState(0);
  const kioskLink = window.location.hash.slice(1);
  return <main className="sm-shell sm-kiosk">
    <header className="sm-hero"><div><h1>Sassy M</h1><p>The professor’s office assistant</p>
      <button type="button" className="sm-secondary" onClick={() => setVisit(number => number + 1)}>Start over</button>
    </div><Robot /></header>
    <QuestionPanel key={`${officeId}-${visit}`} officeId={officeId} kioskLink={kioskLink} />
  </main>;
}

export function SassyMPassword() {
  const api = useApiClient();
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  async function submit(event) {
    event.preventDefault();
    const fields = new FormData(event.currentTarget);
    const currentPassword = fields.get("currentPassword");
    const newPassword = fields.get("newPassword");
    if (newPassword !== fields.get("confirmation")) {
      setError("The new passwords do not match.");
      return;
    }
    setBusy(true);
    setError("");
    try {
      const { user } = await api.request(root + "/accounts/password", payload("POST", { currentPassword, newPassword }));
      signInSession(user);
      window.location.replace("/sassy-m");
    } catch (err) {
      const details = err.message.match(/HTTP 400: (.*)/)?.[1];
      let message;
      try { message = JSON.parse(details).message; } catch { /* API unavailable */ }
      setError(message || "Could not change the password. Sign in again if your session expired.");
    } finally {
      setBusy(false);
    }
  }
  async function backToSignIn() {
    try {
      await api.request("/api/rsr-study/auth/logout", { method: "POST" });
    } finally {
      signOut();
      window.location.replace("/sign-in");
    }
  }
  return <main className="sm-shell sm-kiosk"><section className="sm-card">
    <h1>Set your Sassy M password</h1>
    <p>Replace your temporary password to open the dashboard.</p>
    <form className="sm-form" onSubmit={submit}>
      <label>Temporary password<input name="currentPassword" type="password" autoComplete="current-password" required /></label>
      <label>New password<input name="newPassword" type="password" autoComplete="new-password" required minLength={12} maxLength={256} /></label>
      <label>Confirm new password<input name="confirmation" type="password" autoComplete="new-password" required minLength={12} maxLength={256} /></label>
      <button disabled={busy}>{busy ? "Saving…" : "Set password and open Sassy M"}</button>
      <button type="button" className="sm-secondary" onClick={backToSignIn}>Back to sign-in</button>
    </form>
    {error && <p role="alert">{error}</p>}
  </section></main>;
}

export function SassyMAccount() {
  const api = useApiClient();
  const [status, setStatus] = useState("");
  const [busy, setBusy] = useState(false);
  const [issued, setIssued] = useState(null);
  async function create(event) {
    event.preventDefault();
    const form = event.currentTarget;
    setBusy(true);
    setStatus("");
    setIssued(null);
    try {
      const account = await api.request(root + "/accounts", payload("POST", Object.fromEntries(new FormData(form))));
      form.reset();
      setIssued(account);
      setStatus("Account created. Bloom will ask for a new password at first sign-in.");
    } catch (error) {
      const details = error.message.match(/HTTP 400: (.*)/)?.[1];
      let message;
      try { message = JSON.parse(details).message; } catch { /* use generic feedback */ }
      setStatus(message || "Could not create the account. Check your administrator session and account details.");
    } finally {
      setBusy(false);
    }
  }
  return <main className="sm-shell sm-kiosk"><section className="sm-card">
    <h1>Create a Sassy M account</h1>
    <form className="sm-form" onSubmit={create}>
      <label>Display name<input name="name" required maxLength={120} /></label>
      <label>Email<input name="email" type="email" required maxLength={254} /></label>
      <button disabled={busy}>{busy ? "Creating…" : "Create account"}</button>
    </form>
    {issued && <dl><dt>Login</dt><dd>{issued.login}</dd>
      <dt>Temporary password</dt><dd><code>{issued.temporaryPassword}</code></dd></dl>}
    <p role="status">{status}</p>
  </section></main>;
}
