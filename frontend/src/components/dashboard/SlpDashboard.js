import { useEffect, useState } from "react";
import { useNavigate } from "react-router-dom";
import DashboardLayout from "./DashboardLayout";
import LessonCard from "../LessonCard";
import { StudentCard } from "../../pages/StudentCard";
import { CustomizeRobotCard } from "../../pages/CustomizeRobotCard";
import { StartLessonCard } from "../StartLesson";
import { RobotIdleControlPanel } from "../RobotIdleControlPanel";
import { RobotVoiceControl } from "../RobotVoiceControl";
import { useApiClient } from "../../context/ApiClientContext";
import { useRobotPairing } from "../../context/RobotPairingContext";
import { getSession } from "../../utils/auth";

const NOTES_KEY = "lessonNotes";

function useNotes() {
  const [map, setMap] = useState({});
  useEffect(() => {
    try {
      const raw = localStorage.getItem(NOTES_KEY);
      setMap(raw ? JSON.parse(raw) : {});
    } catch {
      setMap({});
    }
  }, []);
  function addNote(studentId, lessonId, text) {
    const next = { ...map };
    next[studentId] = next[studentId] || {};
    next[studentId][lessonId] = next[studentId][lessonId] || [];
    next[studentId][lessonId].push({ text, ts: Date.now() });
    setMap(next);
    localStorage.setItem(NOTES_KEY, JSON.stringify(next));
  }
  function getNotes(studentId, lessonId) {
    return map?.[studentId]?.[lessonId] || [];
  }
  return { addNote, getNotes };
}

export default function SlpDashboard() {
  const navigate = useNavigate();
  const apiClient = useApiClient();
  const isAdmin = getSession()?.role?.toLowerCase() === "admin";
  const [selectedLessonId, setSelectedLessonId] = useState("");
  const [selectedStudentId, setSelectedStudentId] = useState("");
  useNotes();
  const { sessionId, isPaired } = useRobotPairing();
  const [lessons, setLessons] = useState([]);

  const [students, setStudents] = useState([]);

  const [robotProfile, setRobotProfile] = useState(null);
  const [showCustomizeCard, setShowCustomizeCard] = useState(false);
  const [isLoadingProfile, setIsLoadingProfile] = useState(true);

  useEffect(() => {
    async function loadProfile() {
      try {
        const profile = await apiClient.getMyRobotProfile();
        setRobotProfile(profile);
      } catch (err) {
        // No profile set up yet — treat as empty state rather than an error.
        setRobotProfile(null);
      } finally {
        setIsLoadingProfile(false);
      }
    }
    loadProfile();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

  function handleProfileSaved(profile) {
    setRobotProfile(profile);
    setShowCustomizeCard(false);
  }

  useEffect(() => {
    async function loadLessons() {
      try {
        const data = await apiClient.getLessons();
        const session = getSession();
        // The dashboard preview should only surface lessons this user
        // authored, not every public lesson on the platform.
        const ownLessons = (Array.isArray(data) ? data : []).filter((lesson) => {
          const createdById = lesson?.createdById ?? lesson?.CreatedById;
          return session?.id && createdById && createdById === session.id;
        });
        setLessons(ownLessons);
      } catch (error) {
        console.error("Failed to load lessons:", error);
        setLessons([]);
      }
    }
    loadLessons();
  }, [apiClient]);

  useEffect(() => {
    async function loadStudents() {
      try {
        const data = await apiClient.getStudents();

        const normalizedStudents = Array.isArray(data)
          ? data.map((client) => ({
              id: client.studentId,
              fullName: client.studentName,
              email: client.email ?? "N/A",
            }))
          : [];

        setStudents(normalizedStudents);
      } catch (error) {
        console.error("Failed to load students:", error);
        setStudents([]);
      }
    }

    loadStudents();
  }, [apiClient]);

  useEffect(() => {
    if (lessons.length > 0 && !selectedLessonId) {
      setSelectedLessonId(lessons[0].id ?? lessons[0].Id);
    }
  }, [lessons, selectedLessonId]);

  useEffect(() => {
    if (students.length > 0 && !selectedStudentId) {
      setSelectedStudentId(students[0].id);
    }
  }, [students, selectedStudentId]);

  const studentsForLesson = students;

  function goToStudent(student) {
      const id = student.id ?? student.Id;
      navigate(`/student/${id}`);
  }

  return (
    <DashboardLayout
      title="SLP Dashboard"
      actions={
        isAdmin ? (
          <button onClick={() => navigate("/dashboard/admin")} className="rounded-md border border-gray-300 bg-white px-3 py-1.5 text-sm font-semibold text-gray-700 shadow-xs hover:bg-gray-50 focus-visible:outline-2 focus-visible:outline-offset-2 focus-visible:outline-indigo-600">
            Back to admin dashboard
          </button>
        ) : null
      }
    >
      <StartLessonCard />

      {isPaired && sessionId && (
        <div className="mt-6 space-y-4">
          <RobotIdleControlPanel sessionId={sessionId} />
          <RobotVoiceControl sessionId={sessionId} />
        </div>
      )}

      <section className="mt-6 rounded-lg bg-white p-4 shadow">
        <div className="flex items-center justify-between">
          <h3 className="text-base font-semibold">Your Robot</h3>
          <button
            type="button"
            onClick={() => setShowCustomizeCard(true)}
            className="rounded-md border border-gray-900 bg-indigo-600 px-3 py-1.5 text-sm font-medium text-white shadow-sm hover:bg-indigo-400"
          >
            {robotProfile ? "Edit" : "Customize Your Robot"}
          </button>
        </div>

        {!isLoadingProfile && (
          <div className="mt-3 text-sm text-gray-700">
            {robotProfile ? (
              <div className="flex items-center gap-3">
                <span
                  className="h-3 w-3 rounded-full border border-gray-300"
                  style={{ backgroundColor: robotProfile.colorTheme || "#6366f1" }}
                />
                <span>
                  <span className="font-medium">{robotProfile.nickname || "Unnamed robot"}</span>
                  {robotProfile.personalityTrait ? ` — ${robotProfile.personalityTrait}` : ""}
                  {robotProfile.catchphrase ? ` · "${robotProfile.catchphrase}"` : ""}
                </span>
              </div>
            ) : (
              <p className="text-gray-500">
                You haven't named your robot yet. Give it a name and personality!
              </p>
            )}
          </div>
        )}

        {showCustomizeCard && (
          <div className="mt-4">
            <CustomizeRobotCard
              profile={robotProfile}
              onCancel={() => setShowCustomizeCard(false)}
              onSaved={handleProfileSaved}
            />
          </div>
        )}
      </section>

      <div className="mt-6">
        <section className="rounded-lg bg-white p-4 shadow">
          <div className="flex items-center justify-between">
            <h3 className="text-base font-semibold">Lessons</h3>

            <button
              type="button"
              onClick={() => navigate("/browse-lessons")}
              className="rounded-md bg-indigo-600 px-3 py-1.5 text-sm font-semibold text-white hover:bg-indigo-500"
            >
              View all
            </button>
          </div>

          <div className="mt-3 space-y-3">
            {lessons.map((lesson) => (
              <LessonCard
                key={lesson.id || lesson.Id}
                lesson={lesson}
                onClick={() => {
                  const lessonId = lesson.id ?? lesson.Id;
                  navigate(`/lesson/${lessonId}`);
                }}
              />
            ))}
          </div>
        </section>
      </div>

      <div className="mt-6">
        <section className="rounded-lg bg-white p-4 shadow">
          <div className="flex items-center justify-between">
            <h3 className="text-base font-semibold">Students</h3>
            <button
                type="button"
                onClick={() => navigate("/students")}
                className="rounded-md bg-indigo-600 px-3 py-1.5 text-sm font-semibold text-white hover:bg-indigo-500"
              >
                View all
            </button>
          </div>
          <div className="mt-3 space-y-3 mx-auto w-full">
            {studentsForLesson.map((s) => (
              <StudentCard
                key={s.id}
                name={s.fullName}
                email={s.email}
                active={[]}
                completed={[]}
                selected={selectedStudentId === s.id}
                // onClick={() => setSelectedStudentId(s.id)}
                onClick={() => goToStudent(s)}
              />
            ))}
          </div>
        </section>
      </div>

      {/* <div className="mt-6 grid gap-4 lg:grid-cols-2">
        <section className="rounded-lg bg-white p-4 shadow">
          <h3 className="text-base font-semibold">Add Note</h3>
          <p className="mt-1 text-sm text-gray-600">
            Notes are stored locally for now and can be moved to your API later.
          </p>
          <form onSubmit={handleAddNote} className="mt-3 space-y-3">
            <div className="grid gap-3 sm:grid-cols-2">
              <div>
                <label className="text-xs text-gray-600">Lesson</label>
                <select
                  value={selectedLessonId ?? ""}
                  onChange={(e) => setSelectedLessonId(e.target.value)}
                  className="mt-1 block w-full rounded-md border-gray-300 text-sm"
                >
                  {mockLessons.map((l) => (
                    <option key={l.id} value={l.id}>{l.title}</option>
                  ))}
                </select>
              </div>
              <div>
                <label className="text-xs text-gray-600">Student</label>
                <select
                  value={selectedStudentId ?? ""}
                  onChange={(e) => setSelectedStudentId(e.target.value)}
                  className="mt-1 block w-full rounded-md border-gray-300 text-sm"
                >
                  {students.map((s) => (
                    <option key={s.id} value={s.id}>{s.fullName}</option>
                  ))}
                </select>
              </div>
            </div>
            <textarea
              name="note"
              rows={3}
              placeholder="Write a brief note…"
              className="block w-full rounded-md border-gray-300 p-2 text-sm"
            />
            <button
              type="submit"
              className="rounded-md bg-indigo-600 px-3 py-1.5 text-sm font-semibold text-white hover:bg-indigo-500"
            >
              Save Note
            </button>
          </form>
        </section>

        <section className="rounded-lg bg-white p-4 shadow">
          <h3 className="text-base font-semibold">Notes for Selection</h3>
          <ul className="mt-3 space-y-2 text-sm">
            {getNotes(selectedStudentId, selectedLessonId).length === 0 && (
              <li className="text-gray-600">No notes yet</li>
            )}
            {getNotes(selectedStudentId, selectedLessonId).map((n, i) => (
              <li key={i} className="rounded border p-2">
                <div className="text-gray-800">{n.text}</div>
                <div className="mt-1 text-xs text-gray-500">
                  {new Date(n.ts).toLocaleString()}
                </div>
              </li>
            ))}
          </ul>
        </section>
      </div> */}
    </DashboardLayout>
  );
}
