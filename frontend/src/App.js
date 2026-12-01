// src/App.js
import { Routes, Route, Navigate } from "react-router-dom";

import Layout  from "./components/Layout";
import SignIn from "./pages/SignIn";
import SignUp from "./pages/SignUp";
import { RequireAuth, RequireRole } from "./components/RouteGuards";
import About from "./pages/About";
import Home from "./pages/Home";
import { SassyMAccount, SassyMDashboard, SassyMKiosk, SassyMPassword } from "./pages/SassyM/SassyM";

import AdminDashboard from "./components/dashboard/AdminDashboard";
import TeacherDashboard from "./components/dashboard/TeacherDashboard";
import StudentDashboard from "./components/dashboard/StudentDashboard";
import SlpDashboard from "./components/dashboard/SlpDashboard";

import Lesson from "./pages/Lesson";
import LessonHistory from "./pages/LessonHistory";
import BrowseLessons from "./pages/BrowseLessons";

import Students from "./pages/Students";
import Student from "./pages/Student";

import AddStudentCard from "./pages/AddStudentCard";
import AddLessonCard from "./pages/AddLessonCard";

import LessonView from "./pages/LessonView";
import EditAccount from "./pages/EditAccount";
import Demo from "./pages/Demo";
import RsrAssessment from "./pages/RsrAssessment";
import RsrStudyAdmin from "./pages/RsrStudy/RsrStudyAdmin";
import RsrStudyChild from "./pages/RsrStudy/RsrStudyChild";
import RsrStudyLogin from "./pages/RsrStudy/RsrStudyLogin";
import RsrResearcherAccounts from "./pages/RsrStudy/RsrResearcherAccounts";
import RsrStudyPassword from "./pages/RsrStudy/RsrStudyPassword";
import RsrAnimationEditor from "./pages/RsrStudy/RsrAnimationEditor";
import StudyAccess from "./pages/RsrStudy/StudyAccess";

import ArSrStudy       from "./pages/ArSr/ArSrStudy";
import ArSrResults     from "./pages/ArSr/ArSrResults";
import ArSrSessionDetail from "./pages/ArSr/ArSrSessionDetail";

export default function App() {
  return (
    <Layout>
      <Routes>
        <Route path="/rsr-study/child/:studyId" element={<RsrStudyChild />} />
        <Route path="/rsr-study/login" element={<RsrStudyLogin />} />
        <Route element={<StudyAccess passwordSetup />}>
          <Route path="/rsr-study/password" element={<RsrStudyPassword />} />
        </Route>
        <Route element={<StudyAccess />}>
          <Route path="/rsr-study" element={<RsrStudyAdmin />} />
          <Route path="/rsr-study/animator" element={<RsrAnimationEditor />} />
        </Route>
        <Route element={<StudyAccess adminOnly />}>
          <Route path="/rsr-study/accounts" element={<RsrResearcherAccounts />} />
        </Route>
        {/* Public */}
        <Route path="/" element={<Home />} />
        {/* <Route path="/forgot-password" element={<ForgotPassword />} /> */}
        <Route path="/sign-in" element={<SignIn />} />
        <Route path="/sign-up" element={<SignUp />} />
        <Route path="/about" element={<About />} />
        <Route path="/lessons" element={<Navigate to="/browse-lessons" replace />} />
        <Route path="/browse-lessons" element={<BrowseLessons />} />
        <Route path="/students" element={<Students />} />
        <Route path="/student/:studentId" element={<Student />} />
        <Route path="/lesson/:lessonId" element={<Lesson />} />
        <Route path="/lesson-view" element={<LessonView />} />
        <Route path="/lesson-history/:sessionId" element={<LessonHistory />} />
        <Route path="/demo" element={<Demo />} />
        <Route path="/rsr-assessment" element={<RsrAssessment />} />
        
        <Route path="/add-student" element={<AddStudentCard />} />

        <Route path="/admin" element={<AdminDashboard />} />
        <Route path="/teacher" element={<TeacherDashboard />} />
        <Route path="/student" element={<StudentDashboard />} />
        <Route path="/slp" element={<SlpDashboard />} />

        <Route path="/sassy-m/office/:officeId" element={<SassyMKiosk />} />
        <Route element={<RequireRole allow={["sassym"]} />}>
          <Route path="/sassy-m" element={<SassyMDashboard />} />
          <Route path="/sassy-m/password" element={<SassyMPassword />} />
        </Route>
        <Route element={<RequireRole allow={["admin"]} />}>
          <Route path="/sassy-m/accounts" element={<SassyMAccount />} />
        </Route>

        {/* Protected */}
        <Route element={<RequireAuth />}>
          <Route path="/account" element={<EditAccount />} />
          <Route path="/dashboard">
            <Route element={<RequireRole allow={["admin"]} />}>
              <Route path="admin" element={<AdminDashboard />} />
              <Route path="admin/add-lesson" element={<AddLessonCard />} />
            </Route>
            <Route element={<RequireRole allow={["teacher"]} />}>
              <Route path="teacher" element={<TeacherDashboard />} />
            </Route>
            <Route element={<RequireRole allow={["student"]} />}>
              <Route path="student" element={<StudentDashboard />} />
            </Route>
            <Route element={<RequireRole allow={["slp"]} />}>
              <Route path="slp" element={<SlpDashboard />} />
            </Route>
          </Route>
        </Route>

        {/* Auto RSR study */}
        <Route element={<RequireAuth />}>
          <Route path="/arsr/study"              element={<ArSrStudy />} />
          <Route path="/arsr/results"            element={<ArSrResults />} />
          <Route path="/arsr/sessions/:sessionId" element={<ArSrSessionDetail />} />
        </Route>

        {/* Fallback */}
        <Route path="*" element={<div className="p-3">Not found</div>} />
      </Routes>
    </Layout>
  );
}
